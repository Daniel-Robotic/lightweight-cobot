ARG IMAGE=lwc-local:lwc-jazzy
FROM ${IMAGE}

ARG REVISION=unknown
ARG VERSION=unknown
ARG BUILD_TYPE=release

LABEL org.opencontainers.image.revision="${REVISION}" \
      org.opencontainers.image.version="${VERSION}"

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV PIP_BREAK_SYSTEM_PACKAGES=1

# Симуляционный профиль Gazebo Harmonic: ставится поверх базового образа и
# добавляет только симулятор, плагины и зависимости пакетов симуляции.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRO}-ros-gz \
    ros-${ROS_DISTRO}-gz-ros2-control \
    ros-${ROS_DISTRO}-gz-launch-vendor \
    ros-${ROS_DISTRO}-gz-transport-vendor \
    ros-${ROS_DISTRO}-gz-msgs-vendor \
    ros-${ROS_DISTRO}-gz-tools-vendor \
    python3-numpy \
    python3-yaml \
    python3-websockets \
    libegl1 \
    libgl1-mesa-dri \
    libgles2 \
    libglx-mesa0 \
    mesa-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

COPY src/iiwa_simulation src/iiwa_simulation
COPY src/iiwa_visualization src/iiwa_visualization

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    . /ros2_ws/install/setup.sh && \
    colcon build --base-paths src --packages-select iiwa_simulation iiwa_visualization \
        --mixin release --event-handlers console_direct- && \
    if [ "${BUILD_TYPE}" = "release" ]; then rm -rf src/ build/ log/; fi && \
    echo ". /ros2_ws/install/setup.bash" >> /root/.bashrc

# Корректное завершение ros2 launch по SIGINT (как Ctrl-C) при docker stop.
STOPSIGNAL SIGINT
CMD ["bash"]
