# Proposal

## Why

Верхняя камера описана отдельно от датчиков patron, у них разные источники настроек.

## What Changes

- Согласовать RGB-D, облака точек, фреймы и независимое управление.
- Проверить результат на сценариях «Две камеры D455» до включения в общий профиль.

## Capabilities

### New Capabilities

- `rgbd-cameras`: Две камеры D455.

### Modified Capabilities

## Impact

Область: src/iiwa_config/config/cameras, src/iiwa_simulation, src/iiwa_description/urdf/tools/patron.xacro. Предшественники по дорожной карте: 04.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
