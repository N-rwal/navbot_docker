FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rtabmap-odom \
      ros-jazzy-rtabmap-slam \
      ros-jazzy-navigation2 \
      ros-jazzy-robot-localization \
      ros-jazzy-tf2-geometry-msgs \
      ros-jazzy-rosidl-default-generators \
      ros-jazzy-rosidl-default-runtime \
      ros-jazzy-teleop-twist-keyboard \
      python3-colcon-common-extensions \
      python3-rosdep \
      build-essential \
      cmake \
      git \
      libudev-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
# src/ contains the Lite3 workspace packages:
#   transfer / transfer_interfaces  (UDP <-> ROS bridge, compiled)
#   sllidar_ros2                    (RPLIDAR driver, submodule)
#   lite3_nodes                     (heartbeat + nav-mode bring-up)
#   navbot_docker_bringup           (launch + config)
#   navbot_goal_bridge              (/goal_pose -> NavigateToPose, from core)
COPY core/ros/src ./src
COPY platforms/lite3/ros/src ./src

RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --base-paths src --event-handlers console_direct+ && \
    rm -rf build log

COPY core/docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
