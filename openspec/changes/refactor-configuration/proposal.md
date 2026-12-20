# Proposal

## Why

Поля digital_twin.webots связаны с реализацией симулятора и передаются даже общим узлам.

## What Changes

- **BREAKING** Согласовать схему профиля, приоритеты, диагностику и разрешение путей.
- Проверить результат на сценариях «Настройки запуска» до включения в общий профиль.

## Capabilities

### New Capabilities

- `runtime-settings`: Настройки запуска.

### Modified Capabilities

## Impact

Область: cobot-setting.yaml, src/iiwa_utils/iiwa_utils/setting_loader.py, src/iiwa_config/config. Предшественники по дорожной карте: 01.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
