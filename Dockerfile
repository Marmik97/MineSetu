# syntax=docker/dockerfile:1
# ARM64 ROS 2 Humble container image for Raspberry Pi 5 (8 GB) hardware runtime.
# Builds only hardware and autonomy packages; Gazebo simulation packages are marked with COLCON_IGNORE.

FROM ros:humble-ros-base-jammy

ENV DEBIAN_FRONTEND=noninteractive
ENV ROS_DISTRO=humble
ENV ROVER_WS=/opt/minesetu_ws

RUN apt-get update && apt-get install -y --no-install-recommends \
    python3-colcon-common-extensions \
    python3-numpy \
    python3-scipy \
    python3-serial \
    python3-yaml \
    ros-humble-diagnostic-msgs \
    ros-humble-nav2-behaviors \
    ros-humble-nav2-bt-navigator \
    ros-humble-nav2-controller \
    ros-humble-nav2-costmap-2d \
    ros-humble-nav2-lifecycle-manager \
    ros-humble-nav2-mppi-controller \
    ros-humble-nav2-msgs \
    ros-humble-nav2-planner \
    ros-humble-nav2-regulated-pure-pursuit-controller \
    ros-humble-nav2-rotation-shim-controller \
    ros-humble-nav2-smac-planner \
    ros-humble-rclcpp-components \
    ros-humble-robot-localization \
    ros-humble-robot-state-publisher \
    ros-humble-slam-toolbox \
    ros-humble-tf2-ros \
    ros-humble-v4l2-camera \
    ros-humble-xacro \
    util-linux \
    && rm -rf /var/lib/apt/lists/*

WORKDIR ${ROVER_WS}

COPY config ./config
COPY src ./src
COPY tools ./tools
COPY scripts ./scripts

# Ignore Gazebo-only simulation packages on the Pi 5 container image
RUN touch src/sim_gz/COLCON_IGNORE src/rover_worlds/COLCON_IGNORE && \
    . /opt/ros/humble/setup.sh && \
    colcon build --merge-install --cmake-args -DCMAKE_BUILD_TYPE=Release

ENV ROS_DOMAIN_ID=8
CMD ["/bin/bash", "/opt/minesetu_ws/scripts/pi_run.sh"]
