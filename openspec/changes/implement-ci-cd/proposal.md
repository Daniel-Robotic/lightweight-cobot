# Proposal

## Why

GitHub сейчас публикует документацию; согласованных проверок ПО на двух площадках нет.

## What Changes

- Поэтапно подключить проверки GitHub и GitVerse и публикацию Docker Hub и GHCR.
- Проверить результат на сценариях «Сборка и доставка» до включения в общий профиль.

## Capabilities

### New Capabilities

- `release-pipeline`: Сборка и доставка.

### Modified Capabilities

## Impact

Область: .github/workflows, .gitverse/workflows, scripts/ci. Предшественники по дорожной карте: 16.
Предел работ — симуляция и общие интерфейсы; испытания на физическом роботе исключены.
