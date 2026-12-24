FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rtabmap-ros \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-robot-localization \
      ros-jazzy-rosidl-default-generators \
      ros-jazzy-rosidl-default-runtime \
      ros-jazzy-teleop-twist-keyboard \
      python3-pip \
      python3-serial \
      python3-colcon-common-extensions \
      python3-rosdep \
      build-essential \
      cmake \
      git \
      libudev-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY core/ros/src ./src
COPY platforms/drone/ros/src ./src

# LD06 is disabled for the drone; RPLIDAR S3 (sllidar_ros2) is used.
RUN rm -rf /ws/src/ld06

# ArduPilot DDS message types (flight computer: messages only, no SITL).
# Native dev workspace later: colcon build --packages-skip ardupilot_sitl \
#   --symlink-install --cmake-args=-DCMAKE_BUILD_TYPE=Release
ARG ARDUPILOT_REF=Copter-4.7.3
RUN git clone --depth 1 --branch "${ARDUPILOT_REF}" --filter=blob:none --sparse \
        https://github.com/ArduPilot/ardupilot.git /tmp/ardupilot \
    && git -C /tmp/ardupilot sparse-checkout set Tools/ros2/ardupilot_msgs \
    && cp -r /tmp/ardupilot/Tools/ros2/ardupilot_msgs /ws/src/ \
    && rm -rf /tmp/ardupilot

RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --packages-skip ardupilot_sitl \
      --cmake-args=-DCMAKE_BUILD_TYPE=Release \
      --event-handlers console_direct+ && \
    rm -rf build log

COPY core/docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
