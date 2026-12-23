# Air Bumper (ICRA 2024): headless demo of the authors' PX4 SITL + Gazebo experiment (Sec. VI-A).
#
# Build:  docker build -t airbumper:demo .
# Run:    docker run --rm airbumper:demo                 (baseline + framework, CPU only)
#         docker run --rm airbumper:demo framework       (one part: framework | baseline | grad | yaw)
# Keep the logs:  add  -v "$PWD/out:/out" -e DEMO_OUT=/out   (the folder must be writable by uid 1001)
#
# Authors' code: the four ROS nodes, launch files, world, vehicle, LiDAR model and Velodyne plugin.
# Added here (docker/): position controller, planner and CPU map, which the repository does not contain.

ARG JOBS=2
FROM ros:noetic-ros-base-focal AS base
SHELL ["/bin/bash", "-o", "pipefail", "-c"]
ENV DEBIAN_FRONTEND=noninteractive
RUN apt-get update && apt-get install -y --no-install-recommends \
      build-essential cmake ninja-build git ca-certificates curl xmlstarlet xvfb \
      libgl1-mesa-dri libopencv-dev libeigen3-dev libtinyxml-dev libgeographic-dev geographiclib-tools \
      python3-numpy python3-scipy python3-jinja2 python3-pip python3-setuptools python3-catkin-tools \
      ros-noetic-mavros ros-noetic-mavros-msgs ros-noetic-tf ros-noetic-pcl-ros ros-noetic-pcl-conversions \
      ros-noetic-gazebo-ros ros-noetic-gazebo-plugins ros-noetic-xacro \
 && rm -rf /var/lib/apt/lists/* \
 && geographiclib-get-geoids egm96-5

# ---- PX4 v1.13.3 SITL and the sitl_gazebo plugins used by the vehicle model ----
FROM base AS px4
ARG JOBS
RUN pip3 install --no-cache-dir empy==3.3.4 kconfiglib==14.1.0 jsonschema==4.17.3 packaging==23.1 \
      toml==0.10.2 pyros-genmsg==0.5.8 future==0.18.3
RUN git clone --depth 1 -b v1.13.3 https://github.com/PX4/PX4-Autopilot.git /opt/PX4-Autopilot \
 && cd /opt/PX4-Autopilot \
 && git submodule update --init --depth 1 --recursive \
      src/modules/mavlink/mavlink src/drivers/gps/devices src/lib/events/libevents \
      src/lib/crypto/monocypher src/lib/crypto/libtomcrypt src/lib/crypto/libtommath \
      src/modules/micrortps_bridge/micro-CDR src/drivers/uavcan/libuavcan Tools/sitl_gazebo
RUN apt-get update && apt-get install -y --no-install-recommends \
      qtbase5-dev libgstreamer1.0-dev libgstreamer-plugins-base1.0-dev \
 && rm -rf /var/lib/apt/lists/*
ENV GIT_SUBMODULES_ARE_EVIL=1
# CMake only needs the folders of the other simulators to be non-empty
RUN cd /opt/PX4-Autopilot \
 && for d in jMAVSim simulation-ignition flightgear_bridge jsbsim_bridge; do touch "Tools/$d/unused"; done \
 && cmake -S . -B build/px4_sitl_default -G Ninja -DCONFIG=px4_sitl_default \
 && ninja -C build/px4_sitl_default -j "${JOBS}" px4
RUN cd /opt/PX4-Autopilot/Tools/sitl_gazebo \
 && cmake -S . -B ../../build/px4_sitl_default/build_gazebo \
      -DSEND_ODOMETRY_DATA=ON -DGENERATE_ROS_MODELS=ON \
 && make -C ../../build/px4_sitl_default/build_gazebo -j "${JOBS}" \
      gazebo_barometer_plugin gazebo_groundtruth_plugin gazebo_imu_plugin gazebo_magnetometer_plugin \
      gazebo_mavlink_interface gazebo_motor_model gazebo_multirotor_base_plugin gazebo_gps_plugin
RUN mkdir -p /out/build/px4_sitl_default/build_gazebo /out/Tools/sitl_gazebo && cd /opt/PX4-Autopilot \
 && cp -rL build/px4_sitl_default/etc /out/build/px4_sitl_default/ \
 && cp -a build/px4_sitl_default/bin /out/build/px4_sitl_default/ \
 && cp build/px4_sitl_default/build_gazebo/*.so /out/build/px4_sitl_default/build_gazebo/ \
 && cp -r package.xml launch /out/ && cp Tools/setup_gazebo.bash /out/Tools/ \
 && cp -r Tools/sitl_gazebo/package.xml Tools/sitl_gazebo/worlds /out/Tools/sitl_gazebo/ \
 && mkdir /out/Tools/sitl_gazebo/models \
 && cp -r Tools/sitl_gazebo/models/iris Tools/sitl_gazebo/models/gps /out/Tools/sitl_gazebo/models/

# ---- the authors' packages ----
FROM base
ARG JOBS
COPY --from=px4 /out /opt/PX4-Autopilot
COPY CMakeLists.txt package.xml /ws/src/air_bumper/
COPY config /ws/src/air_bumper/config
COPY include /ws/src/air_bumper/include
COPY launch /ws/src/air_bumper/launch
COPY msg /ws/src/air_bumper/msg
COPY src /ws/src/air_bumper/src
COPY simulation/velodyne_simulator /ws/src/velodyne_simulator
# README, section 3: "Move all provided files in simulation/PX4-Autopilot/ to your PX4-Autopilot directory"
COPY simulation/PX4-Autopilot /opt/PX4-Autopilot
# Upstream CMakeLists.txt has no add_dependencies() on the generated messages, so a clean build
# stops at "air_bumper/CostMap.h: No such file": generate the message headers first.
RUN source /opt/ros/noetic/setup.bash && cd /ws \
 && catkin_make -j"${JOBS}" air_bumper_generate_messages_cpp \
 && catkin_make -j"${JOBS}"
COPY docker/models /opt/demo_models
# Mesh drawn by the authors' LiDAR model. Gazebo would fetch it from the online model database at run time,
# which can block its rendering thread, and then the LiDAR publishes nothing.
RUN base=https://raw.githubusercontent.com/osrf/gazebo_models/8163eb4b5e7e21985c6591d1c0bfb56468c0093f/hokuyo \
 && mkdir -p /opt/demo_models/hokuyo/meshes && cd /opt/demo_models/hokuyo \
 && for f in model.config model.sdf meshes/hokuyo.dae; do curl -fsSL --retry 5 -o "$f" "$base/$f"; done
COPY docker/run_demo.sh docker/controller_planner.py docker/recorder.py docker/evaluate.py /opt/demo/
RUN useradd -m -u 1001 demo
USER demo
WORKDIR /home/demo
ENTRYPOINT ["/bin/bash", "/opt/demo/run_demo.sh"]
CMD ["all"]
