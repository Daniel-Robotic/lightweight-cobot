ARG IMAGE=lwc-local:ros-base-jazzy
FROM ${IMAGE}

ARG REVISION=unknown
ARG VERSION=unknown
ARG BUILD_TYPE=release

LABEL org.opencontainers.image.revision="${REVISION}" \
      org.opencontainers.image.version="${VERSION}"

ENV RMW_IMPLEMENTATION=rmw_cyclonedds_cpp
ENV PIP_BREAK_SYSTEM_PACKAGES=1

# Базовый физический профиль без Gazebo: ros2_control, MoveIt 2,
# API /api/v1, общие библиотеки X11/OpenGL для GUI и внеэкранного рендера.
RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-${ROS_DISTRO}-ros2-control \
    ros-${ROS_DISTRO}-ros2-controllers \
    ros-${ROS_DISTRO}-rmw-cyclonedds-cpp \
    ros-${ROS_DISTRO}-moveit \
    ros-${ROS_DISTRO}-moveit-py \
    ros-${ROS_DISTRO}-ament-cmake-clang-format \
    ros-${ROS_DISTRO}-rosbag2-storage-mcap \
    python3-pip \
    libegl1 \
    libgl1 \
    libgl1-mesa-dri \
    libgles2 \
    libglx-mesa0 \
    libgbm1 \
    libglu1-mesa \
    libx11-6 \
    libxext6 \
    libxrender1 \
    libxkbcommon-x11-0 \
    libsm6 \
    libice6 \
    libxi6 \
    x11-utils \
    xauth \
    mesa-utils \
    && rm -rf /var/lib/apt/lists/*

WORKDIR /ros2_ws

ENV ROS_DISTRO=jazzy

# Манифесты физических пакетов копируются отдельным слоем, чтобы установка
# зависимостей не пересобиралась при изменении исходного кода.
COPY rosdep.yaml /ros2_ws/rosdep.yaml
COPY src/iiwa_msgs/package.xml /tmp/rosdep-src/iiwa_msgs/package.xml
COPY src/iiwa_config/package.xml /tmp/rosdep-src/iiwa_config/package.xml
COPY src/iiwa_description/package.xml /tmp/rosdep-src/iiwa_description/package.xml
COPY src/iiwa_utils/package.xml /tmp/rosdep-src/iiwa_utils/package.xml
COPY src/iiwa_controller/package.xml /tmp/rosdep-src/iiwa_controller/package.xml
COPY src/iiwa_planning/package.xml /tmp/rosdep-src/iiwa_planning/package.xml
COPY src/iiwa_web/package.xml /tmp/rosdep-src/iiwa_web/package.xml
COPY src/iiwa_scene/package.xml /tmp/rosdep-src/iiwa_scene/package.xml
COPY src/iiwa_bringup/package.xml /tmp/rosdep-src/iiwa_bringup/package.xml

RUN echo "yaml file:///ros2_ws/rosdep.yaml" \
        > /etc/ros/rosdep/sources.list.d/50-kuka-local.list && \
    rosdep update && \
    apt-get update && \
    pip3 install --ignore-installed "fastapi>=0.100.0" "starlette>=0.27.0" fastmcp && \
    rosdep install --from-paths /tmp/rosdep-src --ignore-src -r -y && \
    rm -rf /tmp/rosdep-src /var/lib/apt/lists/*

# Исходники физических пакетов копируются после слоя зависимостей.
COPY src/iiwa_msgs src/iiwa_msgs
COPY cobot-setting.yaml /ros2_ws/cobot-setting.yaml
COPY src/iiwa_config src/iiwa_config
COPY src/iiwa_description src/iiwa_description
COPY src/iiwa_utils src/iiwa_utils
COPY src/iiwa_controller src/iiwa_controller
COPY src/iiwa_planning src/iiwa_planning
COPY src/iiwa_web src/iiwa_web
COPY src/iiwa_scene src/iiwa_scene
COPY src/iiwa_bringup src/iiwa_bringup

RUN . /opt/ros/${ROS_DISTRO}/setup.sh && \
    colcon build --base-paths src --mixin release --event-handlers console_direct- && \
    if [ "${BUILD_TYPE}" = "release" ]; then rm -rf src/ build/ log/; fi && \
    echo ". /ros2_ws/install/setup.bash" >> /root/.bashrc

# Корректное завершение ros2 launch по SIGINT (как Ctrl-C) при docker stop.
STOPSIGNAL SIGINT
CMD ["bash"]
