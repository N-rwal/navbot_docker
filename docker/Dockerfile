FROM ros:jazzy-ros-base

ENV DEBIAN_FRONTEND=noninteractive

RUN apt-get update && apt-get install -y --no-install-recommends \
      ros-jazzy-rtabmap-ros \
      ros-jazzy-navigation2 \
      ros-jazzy-nav2-bringup \
      ros-jazzy-robot-localization \
      ros-jazzy-mavros \
      ros-jazzy-mavros-extras \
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

RUN bash -lc "source /opt/ros/jazzy/setup.bash && ros2 run mavros install_geographiclib_datasets.sh"

WORKDIR /ws
COPY src ./src

RUN . /opt/ros/jazzy/setup.sh && \
    colcon build --base-paths src --event-handlers console_direct+ && \
    rm -rf build log

COPY docker/entrypoint.sh /entrypoint.sh
RUN chmod +x /entrypoint.sh

ENTRYPOINT ["/entrypoint.sh"]
CMD ["bash"]
