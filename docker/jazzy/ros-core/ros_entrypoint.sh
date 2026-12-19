#!/bin/bash
set -e

# Подключаем окружение ROS 2 и рабочую область проекта, затем передаём
# управление дочерней команде через exec, чтобы сигналы доходили до неё.
source "/opt/ros/${ROS_DISTRO:-jazzy}/setup.bash"
if [ -f /ros2_ws/install/setup.bash ]; then
    source /ros2_ws/install/setup.bash
fi
exec "$@"
