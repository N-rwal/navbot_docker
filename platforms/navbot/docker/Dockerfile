FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rtabmap-ros \
      ros-jazzy-imu-tools \
      ros-jazzy-teleop-twist-keyboard \
      python3-pip \
      python3-serial \
      python3-smbus \
      python3-smbus2 \
      python3-colcon-common-extensions \
      python3-rosdep \
      build-essential \
      cmake \
      git \
      libudev-dev \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ws
COPY core/ros/src ./src
COPY platforms/navbot/ros/src ./src
COPY platforms/navbot/third_party ./third_party

# Yahboom IMU vendor library (pure python). Not a ROS package, so kept out of src/.
RUN python3 -m pip install --break-system-packages --no-cache-dir ./third_party/YbImuLib

RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --base-paths src --event-handlers console_direct+ && \
    rm -rf build log

COPY core/docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
