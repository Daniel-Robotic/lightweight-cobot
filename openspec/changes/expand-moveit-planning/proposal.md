# Proposal

## Why

В move_to_pose_server.py ключ ompl закреплён за RRTConnect, а MoveToJoints не содержит выбора алгоритма.

## What Changes

- Открыть доступ ко всем совместимым алгоритмам Jazzy и явному выбору кандидата.
- Проверить результат на сценариях «Планирование и кинематика» до включения в общий профиль.

## Capabilities

### New Capabilities

- `moveit-planning`: Планирование и кинематика.

### Modified Capabilities

## Impact

Область: src/iiwa_planning, src/iiwa_config/config/moveit, src/iiwa_msgs/action. Предшественники по дорожной карте: 05.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
