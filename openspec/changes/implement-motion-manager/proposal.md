# Proposal

## Why

Веб-публикация траекторий и выполнение MoveIt конкурируют за привод.

## What Changes

- **BREAKING** Ввести Motion Manager, диспетчер задач и режимы исполнения.
- Проверить результат на сценариях «Владение движением» до включения в общий профиль.

## Capabilities

### New Capabilities

- `motion-ownership`: Владение движением.

### Modified Capabilities

## Impact

Область: src/iiwa_planning, src/iiwa_msgs, src/iiwa_web/iiwa_web/trajectory.py. Предшественники по дорожной карте: 07.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
