# Proposal

## Why

WebotsLauncher и WebotsController требуют отдельной установки Webots.

## What Changes

- **BREAKING** Перевести симуляцию на ros_gz и gz_ros2_control с единым временем.
- Проверить результат на сценариях «Симуляция Gazebo Harmonic» до включения в общий профиль.

## Capabilities

### New Capabilities

- `gazebo-runtime`: Симуляция Gazebo Harmonic.

### Modified Capabilities

## Impact

Область: src/iiwa_bringup/launch/iiwa.launch.py, src/iiwa_description/urdf/iiwa7.urdf.xacro, src/iiwa_config/config/moveit/iiwa_controller.yaml. Предшественники по дорожной карте: 02.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
