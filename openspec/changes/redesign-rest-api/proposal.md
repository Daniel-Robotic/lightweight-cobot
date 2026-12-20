# Proposal

## Why

Маршруты YAML и ручные обработчики дублируют управление ROS и не дают общей модели задач.

## What Changes

- **BREAKING** Заменить старые маршруты на /api/v1 и потоковую передачу.
- Проверить результат на сценариях «Версионированный REST API» до включения в общий профиль.

## Capabilities

### New Capabilities

- `robot-api`: Версионированный REST API.

### Modified Capabilities

## Impact

Область: src/iiwa_web/iiwa_web, src/iiwa_config/config/api_endpoints.yaml, src/iiwa_msgs. Предшественники по дорожной карте: 06,08,09,10,11.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
