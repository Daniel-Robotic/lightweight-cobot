# Proposal

## Why

Старые сценарии установки, ресурсы и импорты могут сохранить скрытую зависимость от Webots.

## What Changes

- **BREAKING** Удалить остаточные зависимости и подтвердить установку без старого симулятора.
- Проверить результат на сценариях «Работа без Webots» до включения в общий профиль.

## Capabilities

### New Capabilities

- `webots-free-runtime`: Работа без Webots.

### Modified Capabilities

## Impact

Область: scripts/install_webots.sh, src/iiwa_utils, src/iiwa_description, docker/jazzy, cobot. Предшественники по дорожной карте: 17.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
