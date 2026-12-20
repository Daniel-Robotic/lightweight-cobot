# Proposal

## Why

Стол и окружение в iiwa.wbt привязаны к PROTO, но положение базы и TCP необходимо сохранить.

## What Changes

- Перенести стол, инструмент, крепления и два мира SDF.
- Проверить результат на сценариях «Геометрия рабочего места» до включения в общий профиль.

## Capabilities

### New Capabilities

- `robot-workspace`: Геометрия рабочего места.

### Modified Capabilities

## Impact

Область: src/iiwa_description/gazebo, src/iiwa_description/urdf/tools/patron.xacro, src/iiwa_config/config/tools.yaml. Предшественники по дорожной карте: 03.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
