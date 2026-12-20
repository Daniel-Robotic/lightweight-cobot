# Proposal

## Why

Точка удержания и stop_execution не доказывают плавность торможения или неподвижность.

## What Changes

- Объединить отмену, stop и stop-and-lock, проверять остановку по обратной связи.
- Проверить результат на сценариях «Управляемое торможение» до включения в общий профиль.

## Capabilities

### New Capabilities

- `controlled-stop`: Управляемое торможение.

### Modified Capabilities

## Impact

Область: src/iiwa_planning, src/iiwa_config/config/moveit, src/iiwa_msgs, src/iiwa_web/iiwa_web/main.py. Предшественники по дорожной карте: 08.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
