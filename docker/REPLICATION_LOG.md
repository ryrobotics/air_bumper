---
venue: ICRA
year: 2024
repo: ryrobotics__air_bumper
url: https://github.com/ryrobotics/air_bumper
commit: 6f1b21c
paper: "Air Bumper: A Collision Detection and Reaction Framework for Autonomous MAV Navigation"
languages: C++, Python (demo scripts)
ros: ROS 1 Noetic
upstream_docker: none
replication_files: Dockerfile, docker/ (run_demo.sh, controller_planner.py, recorder.py, evaluate.py, models/imu_gazebo/)
base_image: ros:noetic-ros-base-focal
gpu_required: "no"
data: none (simulation; world and vehicle bundled, PX4 v1.13.3 built in the image)
demo: "the paper's glass-door experiment in PX4 SITL + Gazebo, without and with Air Bumper; position controller, planner and map are stand-ins"
run_command: "docker build -t osrr/ryrobotics__air_bumper:demo . && docker run --rm osrr/ryrobotics__air_bumper:demo"
result: partial
result_detail: "Gazebo glass-door test (Fig. 4): without the framework 5/5 runs crash at door 1; with it all checks pass in 3/10 planned runs at the 50 Hz default IMU stream (4/6 in later runs, 4/6 in a check with alternating rates) and in 17/17 at 125 Hz, whose reaction delay (0.16 s) is close to the paper's 0.18 s; reaction 0.46 m; controller, planner and map are stand-ins, no real drone"
fixes: "message headers generated before the build (missing add_dependencies); empty stand-in for the XTDrone model imu_gazebo; hokuyo mesh put in the image (its download blocked the simulated LiDAR); UDP ports of a plain PX4 v1.13 given to the launch file (the file has those of XTDrone); only the needed PX4 submodules fetched; own controller, planner and CPU map"
image_size: 4.72 GB
build_minutes: 12
work_minutes: 89
date: "2026-12-23"
---

## Summary

Air Bumper lets a drone survive bumps into things its LiDAR cannot see, such as a glass door: it detects the hit from the
IMU, orders a short move away, and adds the surface to the map. The authors' four ROS nodes, simulation world, vehicle and
LiDAR plugin were run unchanged with PX4 v1.13.3 and Gazebo 11, repeating the simulation of Section VI-A (Fig. 4).

- Without the framework the drone hit the first glass door and fell in every run (5 of 5), as the paper says.
- With it, the first contact with each door was always detected, with the right direction, and the ordered move was 0.46 m.
- Recovery after the hit was less reliable. With PX4's default IMU stream (50 Hz) only 3 of the 10 planned runs met all the
  checks. With a faster stream (125 Hz), 10 of 10 did. The faster stream also gives the reaction delay of the paper.

The result is **partial**. The repository does not contain the position controller, the motion planner or the mapper used in
the paper, so simple replacements were written here, and they affect the recovery and the route. The experiments with the
real drone were not repeated. The paper gives no success rate for the simulation.

## Repository

| Part | Origin |
|---|---|
| `imu_detection`, `air_bumper_node`, `add_point_cloud`, `GradMap`; the `*_sitl.launch` files | authors, unchanged |
| World, vehicle, LiDAR model, PX4 launch files, Velodyne plugin (`simulation/`) | authors, unchanged |
| PX4 v1.13.3, sitl_gazebo, MAVROS | public releases (README links the v1.13 documentation) |
| Position controller (`engage`, `move_act`, `action_confrim`) | **stand-in**; the README leaves it to the user |
| Planner: A* at the flight altitude, 1 m/s, 0.7 m clearance | **stand-in** for GTO-MPC, which is not released |
| Map: LiDAR voxels plus the authors' collision cloud | **stand-in** for Collision-Aware-GIE-Mapping (another repository, needs CUDA) |
| Model `imu_gazebo` (empty 1 g link) | **stand-in** for the model of the same name in [XTDrone](https://github.com/robin-shaun/XTDrone) (`sitl_config/models`), a 1 g link with an extra IMU sensor that Air Bumper does not read |

## Steps

1. Read the paper (arXiv 2307.06101v2) and the code. Section VI-A was chosen as the target. The criterion was written before the
   first build:
   A, without the framework WP1 is not reached in 90 s; B, with it WP1, WP2 and WP3 are reached within 300 s; C, a hit is detected
   at both glass doors, the first at each within 30 deg of the true direction; D, every ordered move is 0.46 +/- 0.01 m
   and the drone does not crash (z above 0.3 m, tilt under 60 deg); E, the LiDAR sees the door frame and not the glass.
2. Build problems and fixes:
   - PX4: CMake stops on the empty folders of simulators that are not used (`No download info given for 'jsbsim_bridge'`); a
     placeholder file in each is enough. sitl_gazebo needs Qt5 and GStreamer headers (`Unknown CMake command "QT5_WRAP_CPP"`).
   - Air Bumper: `fatal error: air_bumper/CostMap.h: No such file or directory`. `CMakeLists.txt` has no `add_dependencies` on the
     generated messages. A clean build of the package in this image stopped there every time (5 of 5 with `catkin_make`, with 1 or 2 jobs,
     also when called a second time, and 2 of 2 with `catkin build`). With these two lines at the end of the file, 5 of 5 clean builds worked:
     `add_dependencies(grad_recover ${PROJECT_NAME}_generate_messages_cpp)` and the same for `air_bumper`.
     The image does not change the file; it builds the message headers first.
   - The first image was 12.8 GB because the PX4 command links were copied as full files; now 4.72 GB.
3. Launch: the authors' file uses MAVLink ports 24540/34580. These are the ports of XTDrone's PX4 start script
   (`sitl_config/init.d-posix/rcS`), so the file is right for a PX4 set up with XTDrone. Here PX4 v1.13 is used without XTDrone; its
   ports are 14540/14580, passed as `fcu_url`.
   `air_bumper_node` asks for its mode on the keyboard; the script sends 1 (normal flight) or 2 (reaction).
4. Runs `t01_smoke` and `f1` are **invalid**: the LiDAR published nothing. Its model shows a mesh from the online Gazebo model
   database, and Gazebo's rendering thread waited for that download. With the mesh in the image the LiDAR runs at 15 Hz.
5. Changes made after seeing results (criterion limits never changed):
   - Planner clearance 0.5 -> 0.7 m after `t01_smoke` (0.7 m is the radius in the authors' `pclgen.yaml`).
   - Check D reads the move printed by the authors' node; the recorder compared poses up to 0.1 s apart (0.42 to 0.51 m).
   - Check E uses the drone's true pose. With PX4's estimated pose, the edge of the frame appeared inside the glass area.
   - The planner was not changed after the later failures.
6. Series of runs: 10 planned framework runs at 50 Hz (`m01`-`m10`), 5 more (`r1`-`r5`), 10 at 125 Hz (`h1`-`h10`), 3 without the
   framework (`b1`-`b3`), 3 with gradient recovery (`g1`-`g3`), 3 with the drone turned by 90 deg (`y1`-`y3`), and the default
   command twice (`final` at 50 Hz, `final2` with the shipped image).
   Runs `r1`-`r5` were meant to use a faster IMU stream, but the request was sent too early and had no effect; they are five
   more runs at 50 Hz. The request was then fixed (`h1`-`h10`).
7. The default of the demo was set to the faster stream after `h1`-`h5`, because its reaction delay matches the paper's.

## Result

Default command with the shipped image (`final2`, shortened):

```
[demo] baseline: end = down after 28.0 s sim, 39 s wall
[demo] framework: end = last waypoint reached after 48.6 s sim, 60 s wall
[demo]   detection at 10.1 s, glass door 1 (y=-3), x 0.13 y -2.61: intensity 24.7 m/s2, phi -89.9 deg, theta 83.0 deg
[demo]   detection at 36.3 s, glass door 2 (y=-13), x 0.05 y -12.60: intensity 30.3 m/s2, phi -70.6 deg, theta 81.2 deg
[demo]   reaction at 10.2 s: dx -0.00 dy +0.46 dz +0.04, xy 0.460 m; moved in y after 2-3 s: +0.22 m
[demo]   reaction at 36.3 s: dx -0.15 dy +0.43 dz -0.08, xy 0.460 m; moved in y after 2-3 s: +0.12 m
[demo] ok   baseline: A WP1 not reached
[demo] ok   framework: B waypoints 1-3 reached
[demo] ok   framework: C both glass doors detected, first azimuth within 30 deg of -90
[demo] ok   framework: D reaction 0.46 +/- 0.01 m, no crash
[demo] ok   framework: E LiDAR sees the frame, not the glass
[demo] RESULT: PASS (5/5 checks)
```

All valid runs with the final checks:

| Series | IMU stream | All checks passed | First hit to reaction (median) |
|---|---|---|---|
| Without the framework (`b1`-`b3`, `final`, `final2`) | - | WP1 never reached, 5/5 | - |
| **Framework, planned series (`m01`-`m10`)** | 50 Hz | **3/10** | 0.30 s |
| Framework, extra runs (`r1`-`r5`, `final`) | 50 Hz | 4/6 | 0.29 s |
| Framework, faster stream (`h1`-`h10`, `final2`) | 125 Hz | 11/11 | 0.16 s |
| Gradient recovery on (`g1`-`g3`) | 50 Hz | 3/3 | 0.30 s |
| Drone turned by 90 deg (`y1`-`y3`), outside the criterion | 50 Hz | 0/3 | not computed |

In the planned series the drone recovered cleanly (no new detection and no fall within 5 s) from 8 of 10 hits at door 1 and
3 of 8 at door 2. The other runs hit the glass again and usually fell; one (`m07`) stayed up but did not reach WP3 in 300 s.
Two earlier valid runs are not in the table because check E was still measured wrongly: `f2` passed B, C and D, and `f3dbg`
failed them.

| Quantity | Paper | Here |
|---|---|---|
| Without the framework | hits the glass and crashes (Fig. 4b) | the same, 5/5 |
| With the framework | hits both glass doors, goes around, reaches WP3 (Fig. 4d) | the same route when recovery works |
| Reaction distance | about 0.46 m (Section VI-B, real drone) | 0.460 m ordered |
| Detection to setpoint | about 0.18 s (Fig. 7, 8.21 to 8.39 s, real drone) | 0.30 s at 50 Hz, 0.16 s at 125 Hz |
| Direction of the first hit | 102.1 deg for one hit on the +y side (real drone, true value about 90) | -101 to -71 deg (true value -90) |

`imu_detection` takes the maximum of the samples in a window of 10 after the threshold. This is the sliding window N of Section IV-A, which
the paper describes as a parameter to tune for the hardware, so the delay depends on the stream rate. The paper, the README and the launch
files do not give the rate; both PX4 v1.13 and XTDrone's start script leave this stream at 50 Hz. A faster stream was
followed by better recovery, but the order of these runs was not randomised.

**Alternating runs** (a later check with the shipped image, `framework` part, checks B to E, not in the table): 6 pairs, one run at 50 Hz and then
one at 125 Hz, under the same load (3.6 to 7.8). 50 Hz passed 4/6 and 125 Hz 6/6. This agrees with the series above, so load or run order
alone is an unlikely explanation. Six pairs are too few to prove it by themselves. All framework runs together: 11/22 at 50 Hz and 17/17 at 125 Hz.

**Runs on a second computer** (image built again from the files of this pull request): the default command passed 5/5 checks both times
(125 Hz). The `framework` part at 50 Hz passed 2/6: three of the failures were at door 1 and one at door 2, each after a first hit that was
detected with the right direction and a reaction of 0.46 m. This agrees with the results above. With these runs the totals are
13/28 at 50 Hz, 19/19 at 125 Hz, and 7/7 crashes without the framework. The recovery after the hit depends on the stand-in controller,
planner and map, so these rates do not measure the authors' complete system.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ryrobotics__air_bumper.git
cd ryrobotics__air_bumper
docker build -t osrr/ryrobotics__air_bumper:demo .
docker run --rm osrr/ryrobotics__air_bumper:demo                                  # without and with Air Bumper, about 2 min
docker run --rm -e DEMO_IMU_RATE=0 osrr/ryrobotics__air_bumper:demo framework     # 50 Hz IMU stream (the first series)
docker run --rm osrr/ryrobotics__air_bumper:demo grad                             # also: yaw
```

No GPU or display is needed. The build used 2 jobs (`--build-arg JOBS=<n>` changes it). To keep the recordings, add
`-v <out>:/out -e DEMO_OUT=/out` with a folder that user 1001 can write. Runs differ, so a single run can print `FAIL`.

## Limitations / notes

- **Not covered:** the real drone (Section VI-B, Figs. 5-9), GTO-MPC, and the CUDA mapper. Recovery depends on the controller,
  which is a stand-in, and the simulated drone has bare propellers, not the cage of the paper's drone.
- **Heading.** `air_bumper.cpp` (lines 256-284) applies the hit direction, measured in the body frame, directly in the world
  frame. This is correct for a heading of 0, which the released simulation uses, and the flights of the paper are also along the
  y axis with hits measured on the y axis. For other headings the rotation of Section V-A is needed (`add_point_cloud` has it): with the drone
  turned by 90 deg, the ordered move was parallel to the glass, and none of 3 runs got past the first door.
- **Gradient recovery.** With the distance field of the stand-in map, `grad_flg` runs, but its weight was 0.001 to 0.010 at the
  six hits of `g1`-`g3`, so it hardly changes the move in this world. The code adds the gradient term as a 1 m
  vector; Eq. 6 multiplies it by the 0.46 m reaction distance.
- `GradMap::is_inside_local_volume(const Vector3d&)` (`grad_recover.h:159`) has no `return`. It works in the authors' `Debug`
  build, which `CMakeLists.txt` sets, so the released configuration is not affected. In a small test of this function with g++ 9, `-O0` gave
  the right answers and `-O1` to `-O3` crashed. With `return` added before `is_inside_local_volume(crd);`, `-O0`, `-O2` and `-O3` gave the right answers.
- The world has the open door in the middle (y = -8) and glass at y = -3 and -13, as in Fig. 4(d); the text of Section VI-A
  lists glass at -3 and -8. The launch file flies at 1.5 m; the text says 1 m.
- Simulation ran at 0.96 to 0.99 of real time in the three runs checked (`m02`, `r1`, `r3`), so it was not short of CPU. Other jobs shared the
  machine (load 2 to 8 on 8 threads). The alternating runs had the same load for both stream rates.
