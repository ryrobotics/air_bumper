#!/usr/bin/env python3
"""Record one run as JSON lines and end it: last waypoint reached, vehicle down, or time limit."""
import json
import os
import sys
import threading
import time

import rospy
from air_bumper.msg import activity_pose
from gazebo_msgs.msg import ModelStates
from geometry_msgs.msg import PointStamped, PoseStamped
from sensor_msgs.msg import Imu

NS = "/iris_0/"
WAYPOINTS = [(0, -5, 1.5), (0, -10, 1.5), (0, -15, 1.5)]


class Recorder:
    """Writes events with the simulation time, position from Gazebo and position from PX4."""

    def __init__(self, path, limit):
        self.out = open(path, "w", encoding="utf-8")
        self.limit = limit
        self.lock = threading.Lock()
        self.start = None
        self.truth = None
        self.local = None
        self.key = None
        self.reached = 0
        self.low_since = None
        self.end = None
        self.last_pose = 0.0
        rospy.Subscriber("/gazebo/model_states", ModelStates, self.on_truth, queue_size=1)
        rospy.Subscriber(NS + "mavros/local_position/pose", PoseStamped, self.on_local, queue_size=1)
        rospy.Subscriber(NS + "mavros/imu/data", Imu, self.on_imu, queue_size=100)
        rospy.Subscriber(NS + "imu_detection/crash_point", PointStamped, self.on_crash, queue_size=10)
        rospy.Subscriber(NS + "airbumper/react", PoseStamped, self.on_react, queue_size=10)
        rospy.Subscriber(NS + "move_act", activity_pose, self.on_command, queue_size=10)

    def write(self, kind, **data):
        now = rospy.Time.now().to_sec()
        row = {"t": round(now, 3), "kind": kind, "truth": self.truth, "local": self.local}
        row.update(data)
        with self.lock:
            self.out.write(json.dumps(row) + "\n")

    def on_truth(self, msg):
        if "iris_0" not in msg.name:
            return
        pose = msg.pose[msg.name.index("iris_0")]
        q = pose.orientation
        up = 1 - 2 * (q.x * q.x + q.y * q.y)
        self.truth = [round(v, 4) for v in (pose.position.x, pose.position.y, pose.position.z, up)]
        now = rospy.Time.now().to_sec()
        if now - self.last_pose >= 0.05:
            self.last_pose = now
            self.write("pose")
            self.check(now)

    def check(self, now):
        if self.start is None or self.end:
            return
        x, y, z, up = self.truth
        if self.reached < 3:
            goal = WAYPOINTS[self.reached]
            if sum((a - b) ** 2 for a, b in zip(goal, (x, y, z))) < 0.4 ** 2:
                self.reached += 1
                self.write("waypoint", index=self.reached)
        if now - self.start > 10 and (z < 0.3 or up < 0.5):
            self.low_since = self.low_since or now
            if now - self.low_since > 5:
                self.finish("down")
        else:
            self.low_since = None
        if self.reached == 3:
            self.finish("last waypoint reached")
        elif now - self.start > self.limit:
            self.finish("time limit")

    def finish(self, why):
        self.end = why
        self.write("end", why=why)

    def on_local(self, msg):
        p = msg.pose.position
        self.local = [round(p.x, 4), round(p.y, 4), round(p.z, 4)]

    def on_imu(self, msg):
        a = msg.linear_acceleration
        self.write("imu", acc=[round(a.x, 3), round(a.y, 3), round(a.z, 3)])

    def on_crash(self, msg):
        self.write("crash", point=[msg.point.x, msg.point.y, msg.point.z])

    def on_react(self, msg):
        p = msg.pose.position
        self.write("react", target=[p.x, p.y, p.z])

    def on_command(self, msg):
        p = msg.tgt_pose.pose.position
        key = (msg.type, msg.header, p.x, p.y, p.z)
        if msg.type and key != self.key:
            self.key = key
            if self.start is None:
                self.start = rospy.Time.now().to_sec()
            self.write("command", type=msg.type, header=msg.header, target=[p.x, p.y, p.z])


def main():
    path, limit, wall = sys.argv[1], float(sys.argv[2]), float(sys.argv[3])
    rospy.init_node("recorder")
    rec = Recorder(path, limit)
    begin = time.time()
    while not rospy.is_shutdown() and rec.end is None and time.time() - begin < wall:
        time.sleep(0.2)
    if rec.end is None:
        rec.finish("wall-clock limit")
    rec.write("wall", seconds=time.time() - begin)
    rec.out.flush()
    os.fsync(rec.out.fileno())


if __name__ == "__main__":
    main()
