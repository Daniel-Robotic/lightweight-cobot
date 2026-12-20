#!/usr/bin/env bash
# Сборка ROS 2 workspace в изолированном окружении Jazzy без сети для миксина:
# локальный release.mixin совпадает с Dockerfile ros-base.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
cd "$ROOT_DIR"

ROS_DISTRO="${ROS_DISTRO:-jazzy}"
SETUP_FILE="/opt/ros/${ROS_DISTRO}/setup.bash"
if [[ ! -f "$SETUP_FILE" ]]; then
    echo "Ошибка: не найдено окружение ROS 2 ${ROS_DISTRO}: ${SETUP_FILE}" >&2
    exit 1
fi
# Штатный setup.bash ROS 2 Jazzy обращается к неопределённым переменным
# (например AMENT_TRACE_SETUP_FILES), поэтому source выполняем без -u,
# а затем возвращаем строгий режим.
set +u
# shellcheck disable=SC1090
source "$SETUP_FILE"
set -u

if ! command -v colcon >/dev/null 2>&1; then
    echo "Ошибка: команда colcon не найдена в окружении ROS 2 ${ROS_DISTRO}." >&2
    exit 1
fi

MIXIN_DIR="${HOME}/.colcon/mixin/default"
if [[ ! -f "${MIXIN_DIR}/release.mixin" ]]; then
    mkdir -p "$MIXIN_DIR"
    printf '%s\n' \
        '{"build": {"release": {"cmake-args": ["-DCMAKE_BUILD_TYPE=Release"]}}}' \
        > "${MIXIN_DIR}/release.mixin"
    echo "Создан локальный миксин release: ${MIXIN_DIR}/release.mixin"
fi

if command -v rosdep >/dev/null 2>&1; then
    if [[ -f "${ROOT_DIR}/rosdep.yaml" ]]; then
        echo "Локальный rosdep.yaml: ${ROOT_DIR}/rosdep.yaml"
    fi
    # Ubuntu 24.04 system Python помечен PEP 668: rosdep ставит pip-пакеты
    # через pip, которому нужно разрешить установку в системные пакеты.
    export PIP_BREAK_SYSTEM_PACKAGES=1
    echo "Установка ROS-зависимостей пакетов через rosdep..."
    rosdep install --from-paths src --ignore-src -r -y --rosdistro "${ROS_DISTRO}"
fi

echo "Запуск colcon build --mixin release..."
colcon build --base-paths src --mixin release --event-handlers console_direct-
echo "Сборка colcon --mixin release завершена."
