#!/bin/bash
# Headless PX4 SITL + Gazebo runs of Air Bumper. Usage: run_demo.sh [all|framework|baseline|grad|yaw]
#   baseline   air_bumper_node in mode 1 (normal flight), no collision detection
#   framework  mode 2 with imu_detection and add_point_cloud (the authors' SITL launch files)
#   grad       framework with grad_flag true and a CPU distance field in the GIE message format
#   yaw        framework with the vehicle turned by DEMO_YAW degrees (default 90); not part of the criterion
set -u
PART="${1:-all}"
OUT="${DEMO_OUT:-$(mktemp -d)}"
PX4=/opt/PX4-Autopilot
# 200 Hz gives the reaction delay of the paper (Fig. 7, about 0.18 s); 0 keeps the 50 Hz default of PX4
IMU_RATE="${DEMO_IMU_RATE:-200}"
export LIBGL_ALWAYS_SOFTWARE=1 ROSCONSOLE_STDOUT_LINE_BUFFERED=1 PYTHONUNBUFFERED=1
set +u
source /opt/ros/noetic/setup.bash
source /ws/devel/setup.bash
source /usr/share/gazebo/setup.sh
source "$PX4/Tools/setup_gazebo.bash" "$PX4" "$PX4/build/px4_sitl_default" > /dev/null
set -u
export GAZEBO_MODEL_PATH="$GAZEBO_MODEL_PATH:/opt/demo_models"
export GAZEBO_PLUGIN_PATH="$GAZEBO_PLUGIN_PATH:/ws/devel/lib"
export ROS_PACKAGE_PATH="$ROS_PACKAGE_PATH:$PX4:$PX4/Tools/sitl_gazebo"

run_part() {
  local part="$1" mode=2 limit=300 yaw=0 cost=false launch dir pids=()
  dir="$OUT/$part"
  mkdir -p "$dir"
  launch=/ws/src/air_bumper/launch/air_bumper_sitl.launch
  case "$part" in
    baseline) mode=1; limit=90 ;;
    yaw) yaw="${DEMO_YAW:-90}" ;;
    grad) cost=true
      sed 's/name="grad_flag"  value="false"/name="grad_flag"  value="true"/' "$launch" > "$dir/air_bumper_grad.launch"
      launch="$dir/air_bumper_grad.launch" ;;
  esac
  export ROS_HOME="$dir/ros" ROS_LOG_DIR="$dir/ros/log"
  mkdir -p "$ROS_LOG_DIR"
  echo "[demo] === $part ==="
  # px4_air_bumper.launch has the ports of XTDrone's PX4 start script (24540/34580); PX4 v1.13 itself uses 14540/14580
  setsid xvfb-run -a -s "-screen 0 640x480x24" bash -c "tail -f /dev/null | roslaunch px4 px4_air_bumper.launch gui:=false fcu_url:=udp://:14540@localhost:14580" > "$dir/sim.log" 2>&1 &
  pids+=($!)
  until rosservice list 2>/dev/null | grep -q /iris_0/mavros/param/set; do sleep 1; done
  setsid /opt/demo/controller_planner.py __ns:=iris_0 _out:="$dir" _yaw_deg:="$yaw" _inflation:="${DEMO_INFLATION:-0.7}" _cost_map:="$cost" _imu_rate:="$IMU_RATE" > "$dir/controller.log" 2>&1 &
  pids+=($!)
  if [ "$mode" = 2 ]; then
    setsid roslaunch air_bumper imu_detection_sitl.launch > "$dir/imu_detection.log" 2>&1 &
    pids+=($!)
    setsid roslaunch air_bumper pclgen_sitl.launch > "$dir/pclgen.log" 2>&1 &
    pids+=($!)
  fi
  # air_bumper_node asks on stdin: 1 = normal flight, 2 = collision reaction
  setsid bash -c "(echo $mode; tail -f /dev/null) | roslaunch $launch" > "$dir/air_bumper.log" 2>&1 &
  pids+=($!)
  /usr/bin/python3 /opt/demo/recorder.py "$dir/run.jsonl" "$limit" "${DEMO_WALL:-1200}" > "$dir/recorder.log" 2>&1
  for p in "${pids[@]}"; do kill -INT -- "-$p" 2>/dev/null; done
  sleep 6
  disown -a
  for p in "${pids[@]}"; do kill -KILL -- "-$p" 2>/dev/null; done
  pkill -KILL -u "$(id -u)" -f 'gzserver|bin/px4|rosmaster|Xvfb' || true
  sleep 1
}

if [ "$PART" = all ]; then parts=(baseline framework); else parts=("$PART"); fi
dirs=()
for part in "${parts[@]}"; do run_part "$part"; dirs+=("$OUT/$part"); done
/usr/bin/python3 /opt/demo/evaluate.py "${dirs[@]}"
