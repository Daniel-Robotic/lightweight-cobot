# Design

## Context

WebotsLauncher и WebotsController требуют отдельной установки Webots. Этап 03: Симуляция Gazebo Harmonic. Входные этапы: 02. См. `../../ROADMAP.md`.

## Goals / Non-Goals

**Цель:** Перевести симуляцию на ros_gz и gz_ros2_control с единым временем.

**Вне области:** изменения `src/iiwa_controller`, `src/iiwa_sunrise`, `doc/`, команды физическому оборудованию и допуск новых функций на стенд.

## Decisions

Вместо отдельного драйвера использовать официальный gz_ros2_control/GazeboSimSystem и системный плагин Harmonic. В simulation_nodes.py запускать сервер, мост /clock GZ→ROS, публикацию robot_description и создание модели из того же Xacro. Дождаться manager плагина, активировать joint_state_broadcaster и iiwa_arm_controller по готовности, затем MoveIt. Физическая ветка controllers.launch.py сохраняет собственный manager. Сначала использовать минимальную сцену.

Затрагиваемые компоненты: src/iiwa_bringup/launch/iiwa.launch.py, src/iiwa_description/urdf/iiwa7.urdf.xacro, src/iiwa_config/config/moveit/iiwa_controller.yaml.


## Risks / Trade-offs

Критический случай: симуляция приостановлена. Условие приёмки: время движения не продвигается, диагностика по монотонным часам остаётся доступна.
Переход выполняется изолированно в dev. При нарушении контракта остановить приёмку, сохранить диагностику и вернуть совместимый комплект кода и профиля предыдущего этапа, не переключая режим оборудования.
