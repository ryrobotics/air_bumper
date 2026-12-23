#!/usr/bin/env python3
"""Stand-ins for the parts of the Air Bumper system that its repository does not contain.

1. Position controller (README, section 2: "a custom PX4 controller module"): serves `engage`, follows
   `move_act` (air_bumper/activity_pose) through MAVROS and answers on `action_confrim` (upstream spelling).
   Commands of type "crash" go to PX4 at once as a position setpoint, as the paper describes.
2. Planner (the paper uses GTO-MPC, not released): A* on a 2D slice of the map at the flight altitude.
3. Map (the paper uses the CUDA package Collision-Aware-GIE-Mapping): voxels hit by the LiDAR plus the
   collision cloud of the authors' add_point_cloud node. With ~cost_map true it also publishes a local
   distance field in the format of GIE, which the authors' gradient-based recovery reads.
"""
import heapq
import json
import math
import os
import threading

import numpy as np
import rospy
from air_bumper.msg import CostMap, activity_pose, confirmation
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PoseStamped
from mavros_msgs.msg import ParamValue, PositionTarget
from mavros_msgs.srv import MessageInterval, ParamSet
from scipy.ndimage import distance_transform_edt
from sensor_msgs.msg import PointCloud2
from std_srvs.srv import Empty, EmptyResponse

RES = 0.1
ORIGIN = np.array([-6.0, -18.0, 0.0])
SHAPE = (120, 220, 40)


def cloud_xyz(msg):
    """Return the finite x, y, z values of a PointCloud2 as an (N, 3) array."""
    offsets = {f.name: f.offset for f in msg.fields}
    kind = np.dtype({"names": ["x", "y", "z"], "formats": ["<f4"] * 3,
                     "offsets": [offsets[k] for k in "xyz"], "itemsize": msg.point_step})
    raw = np.frombuffer(msg.data, dtype=kind, count=msg.width * msg.height)
    pts = np.stack([raw["x"], raw["y"], raw["z"]], axis=1).astype(float)
    return pts[np.isfinite(pts).all(axis=1)]


def rotation(q):
    """Rotation matrix of a geometry_msgs quaternion."""
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
                     [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
                     [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)]])


class Stack:
    """Controller, planner and map in one node."""

    def __init__(self):
        self.alt = rospy.get_param("~altitude", 1.5)
        self.speed = rospy.get_param("~speed", 1.0)
        self.yaw = math.radians(rospy.get_param("~yaw_deg", 0.0))
        self.inflate = rospy.get_param("~inflation", 0.7)  # radius in config/pclgen.yaml
        self.window = rospy.get_param("~recovery_window", 5.0)
        self.stats_file = os.path.join(rospy.get_param("~out"), "lidar_stats.json")
        self.lock = threading.Lock()
        self.pose = None
        self.engaged = False
        self.key = None
        self.cmd = None
        self.cmd_time = None
        self.in_goal_since = None
        self.confirmed = True
        self.path = None
        self.path_s = 0.0
        self.hold = None
        self.hits = np.zeros(SHAPE, dtype=np.int32)
        self.bumped = np.zeros(SHAPE, dtype=bool)
        self.map_changed = False
        self.first_bump = False
        self.stats = {"clouds": 0, "points": 0, "glass_points": 0, "frame_points": 0}
        self.skip = 0
        self.truth = None  # Gazebo pose, only for the statistics of what the LiDAR sees

        self.setpoint = rospy.Publisher("mavros/setpoint_raw/local", PositionTarget, queue_size=1)
        self.confirm = rospy.Publisher("action_confrim", confirmation, queue_size=5)
        self.cost_pub = None
        if rospy.get_param("~cost_map", False):
            self.cost_pub = rospy.Publisher("cost_map", CostMap, queue_size=1)
            rospy.Timer(rospy.Duration(0.5), self.publish_cost_map)
        rospy.Subscriber("mavros/local_position/pose", PoseStamped, self.on_pose, queue_size=1)
        rospy.Subscriber("move_act", activity_pose, self.on_command, queue_size=5)
        rospy.Subscriber("/velodyne_points", PointCloud2, self.on_lidar, queue_size=1, buff_size=2 ** 22)
        rospy.Subscriber("/forbid_reg_cloud", PointCloud2, self.on_collision_cloud, queue_size=1)
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_truth, queue_size=1)
        rospy.Service("engage", Empty, self.on_engage)

    # ---------------------------------------------------------------- inputs
    def on_pose(self, msg):
        self.pose = msg

    def on_truth(self, msg):
        if "iris_0" in msg.name:
            self.truth = msg.pose[msg.name.index("iris_0")]

    def position(self):
        p = self.pose.pose.position
        return np.array([p.x, p.y, p.z])

    def on_engage(self, _):
        self.hold = np.array([0.0, 0.0, self.alt])
        self.engaged = True
        return EmptyResponse()

    def on_command(self, msg):
        if not msg.type or self.pose is None:
            return
        p = msg.tgt_pose.pose.position
        key = (msg.type, msg.header, p.x, p.y, p.z)
        with self.lock:
            if key == self.key:
                return
            self.key = key
            self.cmd = (msg.type, msg.header, np.array([p.x, p.y, p.z]))
            self.cmd_time = rospy.Time.now()
            self.confirmed = False
            self.in_goal_since = None
            self.path = None
        rospy.loginfo("[stand-in] command %s #%d -> (%.2f, %.2f, %.2f)", *key)

    def mark(self, pts):
        idx = np.floor((pts - ORIGIN) / RES).astype(int)
        return idx[((idx >= 0) & (idx < np.array(SHAPE))).all(axis=1)]

    def on_lidar(self, msg):
        self.skip += 1
        if self.skip % 3 or self.pose is None:
            return
        pts = cloud_xyz(msg)
        dist = np.linalg.norm(pts, axis=1)
        pts = pts[(dist > 0.5) & (dist < 29.0)]
        if not self.first_bump and self.truth is not None:
            self.count_door_points(pts)
        pts = self.to_world(pts, self.pose.pose)
        cells = np.unique(self.mark(pts), axis=0)
        self.hits[tuple(cells.T)] += 1

    @staticmethod
    def to_world(pts, pose):
        p = pose.position
        return pts @ rotation(pose.orientation).T + np.array([p.x, p.y, p.z + 0.08])

    def count_door_points(self, pts):
        pts = self.to_world(pts, self.truth)
        door = (np.abs(pts[:, 1] + 3.0) < 0.3) & (pts[:, 2] > 0.3) & (pts[:, 2] < 3.0)
        self.stats["clouds"] += 1
        self.stats["points"] += int(len(pts))
        self.stats["glass_points"] += int((door & (np.abs(pts[:, 0]) < 1.6)).sum())
        self.stats["frame_points"] += int((door & (np.abs(np.abs(pts[:, 0]) - 2.0) < 0.3)).sum())

    def on_collision_cloud(self, msg):
        if msg.width * msg.height == 0:
            return
        if not self.first_bump:
            self.first_bump = True
        before = int(self.bumped.sum())
        self.bumped[tuple(self.mark(cloud_xyz(msg)).T)] = True
        if int(self.bumped.sum()) != before:
            self.map_changed = True

    # ---------------------------------------------------------------- map and planner
    def clearance(self):
        """Distance [m] of each 2D cell to the nearest obstacle in the slice around the flight altitude."""
        lo, hi = int((self.alt - 0.4) / RES), int((self.alt + 0.4) / RES)
        occupied = ((self.hits >= 3) | self.bumped)[:, :, lo:hi].any(axis=2)
        return distance_transform_edt(~occupied) * RES

    def plan(self, start, goal):
        """A* in 2D; cells nearer than the inflation radius are allowed but cost 50 times more."""
        dist = self.clearance()
        cell = 1.0 + 50.0 * (dist < self.inflate)
        a = tuple(np.floor((start[:2] - ORIGIN[:2]) / RES).astype(int))
        b = tuple(np.floor((goal[:2] - ORIGIN[:2]) / RES).astype(int))
        steps = [(i, j, math.hypot(i, j)) for i in (-1, 0, 1) for j in (-1, 0, 1) if i or j]
        cost, parent, heap = {a: 0.0}, {}, [(0.0, a)]
        done = set()
        while heap:
            _, u = heapq.heappop(heap)
            if u == b:
                break
            if u in done:
                continue
            done.add(u)
            for di, dj, length in steps:
                v = (u[0] + di, u[1] + dj)
                if not (0 <= v[0] < SHAPE[0] and 0 <= v[1] < SHAPE[1]) or dist[v] == 0.0:
                    continue
                new = cost[u] + length * cell[v]
                if new < cost.get(v, math.inf):
                    cost[v] = new
                    parent[v] = u
                    heapq.heappush(heap, (new + math.hypot(v[0] - b[0], v[1] - b[1]), v))
        if b not in parent:
            return None
        cells = [b]
        while cells[-1] != a:
            cells.append(parent[cells[-1]])
        line = (np.array(cells[::-1]) + 0.5) * RES + ORIGIN[:2]
        padded = np.pad(line, ((4, 4), (0, 0)), mode="edge")
        line = np.stack([np.convolve(padded[:, k], np.ones(9) / 9, mode="valid") for k in (0, 1)], axis=1)
        line[0], line[-1] = start[:2], goal[:2]
        return line

    def new_path(self, goal):
        path = self.plan(self.position(), goal)
        if path is None:
            rospy.logwarn_throttle(5, "[stand-in] no path")
            return
        length = np.r_[0.0, np.cumsum(np.linalg.norm(np.diff(path, axis=0), axis=1))]
        self.path, self.path_len, self.path_s = path, length, 0.0
        rospy.loginfo("[stand-in] path of %.1f m, x in [%.1f, %.1f]", length[-1], path[:, 0].min(), path[:, 0].max())

    def blocked(self):
        ahead = self.path[self.path_len >= self.path_s]
        idx = np.floor((ahead - ORIGIN[:2]) / RES).astype(int)
        return bool((self.clearance()[tuple(idx.T)] < 0.3).any())

    def publish_cost_map(self, _):
        if self.pose is None:
            return
        size = np.array([100, 100, 30])
        corner = np.floor((self.position() - ORIGIN) / RES).astype(int) - size // 2
        local = np.zeros(size, dtype=bool)
        world = np.argwhere(self.hits >= 3) - corner
        world = world[((world >= 0) & (world < size)).all(axis=1)]
        local[tuple(world.T)] = True
        field = np.zeros(size[::-1], dtype=np.dtype([("d", "<f4"), ("s", "u1"), ("o", "u1"), ("pad", "<u2")]))
        if local.any():
            field["d"] = distance_transform_edt(~local).transpose(2, 1, 0)
        field["s"] = 1
        msg = CostMap()
        msg.header.stamp = rospy.Time.now()
        msg.x_size, msg.y_size, msg.z_size = (int(v) for v in size)
        msg.width = RES
        msg.type = CostMap.TYPE_EDT
        msg.payload8 = field.tobytes()
        self.cost_pub.publish(msg)

    # ---------------------------------------------------------------- control loop
    def send(self, pos, vel=(0.0, 0.0)):
        msg = PositionTarget()
        msg.header.stamp = rospy.Time.now()
        msg.coordinate_frame = PositionTarget.FRAME_LOCAL_NED
        msg.type_mask = (PositionTarget.IGNORE_AFX | PositionTarget.IGNORE_AFY | PositionTarget.IGNORE_AFZ
                         | PositionTarget.IGNORE_YAW_RATE)
        msg.position.x, msg.position.y, msg.position.z = pos
        msg.velocity.x, msg.velocity.y = vel
        msg.yaw = self.yaw
        self.setpoint.publish(msg)

    def finish(self, name):
        kind, header, _ = self.cmd
        self.confirmed = True
        self.confirm.publish(confirmation(confheader=header, name=name, done=1, info=""))
        rospy.loginfo("[stand-in] confirm %s #%d", kind, header)

    def step(self, dt, now):
        if not self.engaged:
            p = self.position()
            self.send((p[0], p[1], p[2] - 0.2))
            return
        if self.cmd is None or (self.path is None and self.cmd[0] != "crash"
                                and self.position()[2] < self.alt - 0.2 and self.hold is not None):
            self.send(self.hold)
            return
        kind, _, goal = self.cmd
        if kind == "crash":
            self.hold = goal
            self.send(goal)
            if not self.confirmed and (now - self.cmd_time).to_sec() > self.window:
                self.finish("crash")
            return
        if self.path is None or (self.map_changed and self.blocked()):
            self.map_changed = False
            self.new_path(goal)
        if self.path is None:
            self.send(self.hold)
            return
        self.path_s = min(self.path_s + self.speed * dt, self.path_len[-1])
        xy = [np.interp(self.path_s, self.path_len, self.path[:, k]) for k in (0, 1)]
        ahead = [np.interp(self.path_s + 0.1, self.path_len, self.path[:, k]) for k in (0, 1)]
        vel = (np.array(ahead) - xy) / 0.1 * self.speed
        self.hold = np.array([xy[0], xy[1], goal[2]])
        self.send(self.hold, vel)
        if np.linalg.norm(self.position() - goal) < 0.3:
            self.in_goal_since = self.in_goal_since or now
            if not self.confirmed and (now - self.in_goal_since).to_sec() > 1.0:
                self.finish("waypoint")
        else:
            self.in_goal_since = None

    def set_params(self):
        """Upstream hint (scripts/sitl/.tmuxinator.yml): fly OFFBOARD without a remote control."""
        rospy.wait_for_service("mavros/param/set")
        call = rospy.ServiceProxy("mavros/param/set", ParamSet)
        for name, value in (("COM_RCL_EXCEPT", 4), ("NAV_RCL_ACT", 0)):
            while not rospy.is_shutdown() and not call(name, ParamValue(integer=value)).success:
                rospy.sleep(1.0)
            rospy.loginfo("[stand-in] %s = %d", name, value)
        rate = rospy.get_param("~imu_rate", 0)
        if rate:  # HIGHRES_IMU and ATTITUDE_QUATERNION, from which MAVROS makes imu/data
            interval = rospy.ServiceProxy("mavros/set_message_interval", MessageInterval)
            for message in (105, 31):
                while not rospy.is_shutdown() and not interval(message, rate).success:
                    rospy.sleep(1.0)
            rospy.loginfo("[stand-in] IMU stream requested at %d Hz", rate)

    def run(self):
        self.set_params()
        rate = rospy.Rate(30)
        last = rospy.Time.now()
        ticks = 0
        while not rospy.is_shutdown():
            now = rospy.Time.now()
            if self.pose is not None:
                with self.lock:
                    self.step((now - last).to_sec(), now)
            last = now
            ticks += 1
            if ticks % 30 == 0:
                with open(self.stats_file, "w", encoding="utf-8") as handle:
                    json.dump(self.stats, handle)
            rate.sleep()


if __name__ == "__main__":
    rospy.init_node("stand_in_controller")
    try:
        Stack().run()
    except rospy.ROSInterruptException:
        pass
