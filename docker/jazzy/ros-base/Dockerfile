ARG IMAGE=lwc-local:ros-core-jazzy
FROM ${IMAGE}

ARG REVISION=unknown
ARG VERSION=unknown

LABEL org.opencontainers.image.revision="${REVISION}" \
      org.opencontainers.image.version="${VERSION}"

RUN apt-get update && apt-get install --no-install-recommends -y \
    build-essential \
    git \
    python3-colcon-common-extensions \
    python3-colcon-mixin \
    python3-rosdep \
    python3-vcstool \
    && rm -rf /var/lib/apt/lists/*

RUN rosdep init && \
    rosdep update --rosdistro $ROS_DISTRO || true

# Локальный миксин release не зависит от доступности GitHub при сборке образа.
RUN mkdir -p /root/.colcon/mixin/default && \
    printf '%s\n' \
    '{"build": {"release": {"cmake-args": ["-DCMAKE_BUILD_TYPE=Release"]}}}' \
    > /root/.colcon/mixin/default/release.mixin

RUN apt-get update && apt-get install -y --no-install-recommends \
    ros-jazzy-ros-base \
    && rm -rf /var/lib/apt/lists/*
