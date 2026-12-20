#!/usr/bin/env bash
# Подготовка общего окружения ROS 2 Jazzy и Python-зависимостей проверок
# на изолированном runner. Повторный запуск безопасен.
set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/../.." && pwd)"
SUDO=""
if [[ "$(id -u)" -ne 0 ]]; then
    SUDO="sudo"
fi

if [[ -f /opt/ros/jazzy/setup.bash ]]; then
    echo "Окружение ROS 2 Jazzy уже установлено."
else
    echo "Установка ROS 2 Jazzy..."
    # Сначала ставим только базовые предпосылки из штатных репозиториев Ubuntu.
    $SUDO apt-get update -qq
    $SUDO apt-get install -y -qq \
        curl gnupg2 ca-certificates lsb-release software-properties-common \
        python3-pip
    # Пакеты ROS 2 и colcon/rosdep доступны только после подключения ROS-репозитория.
    $SUDO install -d /usr/share/keyrings
    curl -fsSL https://raw.githubusercontent.com/ros/rosdistro/master/ros.key \
        | $SUDO tee /usr/share/keyrings/ros-archive-keyring.gpg >/dev/null
    echo "deb [arch=$(dpkg --print-architecture) signed-by=/usr/share/keyrings/ros-archive-keyring.gpg] http://packages.ros.org/ros2/ubuntu $(lsb_release -cs) main" \
        | $SUDO tee /etc/apt/sources.list.d/ros2.list >/dev/null
    $SUDO apt-get update -qq
    $SUDO apt-get install -y -qq \
        ros-jazzy-ros-base python3-colcon-common-extensions \
        python3-colcon-mixin python3-rosdep
fi

if [[ ! -f /opt/ros/jazzy/setup.bash ]]; then
    echo "Ошибка: окружение ROS 2 Jazzy не найдено после установки." >&2
    exit 1
fi

# Миксин release нужен тестам, которые собирают временные префиксы через
# colcon build --mixin release в отдельных jobs проверок и при локальном запуске.
MIXIN_DIR="${HOME}/.colcon/mixin/default"
if [[ ! -f "${MIXIN_DIR}/release.mixin" ]]; then
    mkdir -p "$MIXIN_DIR"
    printf '%s\n' \
        '{"build": {"release": {"cmake-args": ["-DCMAKE_BUILD_TYPE=Release"]}}}' \
        > "${MIXIN_DIR}/release.mixin"
    echo "Создан локальный миксин release: ${MIXIN_DIR}/release.mixin"
fi

# Локальный rosdep.yaml и база rosdep нужны и при первичной установке,
# и при повторном запуске на runner с уже готовым ROS.
$SUDO install -d /etc/ros/rosdep/sources.list.d
if [[ -f "${ROOT_DIR}/rosdep.yaml" ]]; then
    echo "yaml file://${ROOT_DIR}/rosdep.yaml" \
        | $SUDO tee /etc/ros/rosdep/sources.list.d/50-kuka-local.list >/dev/null
fi
if [[ ! -f /etc/ros/rosdep/sources.list.d/20-default.list ]]; then
    $SUDO rosdep init
fi
rosdep update

# На Ubuntu 24.04 apt-пакеты (например python3-typing-extensions) не имеют
# pip RECORD, и rosdep install -U падает при попытке их удалить. Предварительная
# глобальная установка от root с --ignore-installed создаёт RECORD для этих
# пакетов; выполняется и при повторном запуске, когда ROS уже установлен.
$SUDO pip3 install --break-system-packages --ignore-installed \
    "fastapi>=0.100.0" "starlette>=0.27.0" fastmcp

# Устанавливаем зависимости пакетов из package.xml (Gazebo Harmonic, MoveIt и др.),
# чтобы отдельные jobs проверок видели их без повторной сборки colcon.
export PIP_BREAK_SYSTEM_PACKAGES=1
echo "Установка зависимостей пакетов проекта через rosdep..."
rosdep install --from-paths "${ROOT_DIR}/src" --ignore-src -r -y \
    --rosdistro jazzy

$SUDO python3 -m pip install --quiet --break-system-packages \
    pyyaml pytest httpx websockets rich ruamel.yaml
echo "Окружение проверок готово: ROS 2 Jazzy и Python-зависимости установлены."
