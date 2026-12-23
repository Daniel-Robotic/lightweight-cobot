# Отчёт приёмки изменения `implement-ci-cd`

- Дата проверки: 2026-12-23
- Ревизия: `7562bd48c5bf1ff8671adf129fe4f7b1a1615622` (ветка `dev`)
- Рабочая копия: `/home/daniel/dev/ros2_iiwa7`; проверялась закоммиченная ревизия, незакоммиченные изменения других задач в проверку не входили.
- Защищённые деревья `src/iiwa_controller`, `src/iiwa_sunrise`, `doc` относительно `db2751b` не изменялись.

## Профильная проверка 17 и границы

| Проверка | Команда | Результат |
|---|---|---|
| Качество и workflow | `python3 scripts/ci/quality.py --report /tmp/opencode/quality17.json` | пройдено: Python-файлов 72, shell-скриптов 2, workflow 3, выражений 48; события, метки и запреты публикации подтверждены |
| Контракт сборки и доставки | `python3 -m pytest -q --junitxml=/tmp/opencode/checks17/release-pipeline.xml tests/contracts/test_release_pipeline.py` | `21 passed in 5.98s` |
| Границы пакетов | `python3 -m pytest -q --junitxml=/tmp/opencode/checks17/package-boundaries.xml tests/contracts/test_package_boundaries.py` | `6 passed in 131.50s` |

Контракт `test_release_pipeline.py` подтвердил сценарии «События», «Метки» и «Частичный отказ» на локальных OCI-реестрах, включая одинаковый digest в обоих реестрах и повтор без пересборки; проверка границ подтвердила сохранность контрактов потребителей.

## Реальные проверки площадок

- **GitHub:** прогон [51245063033](https://github.com/Daniel-Robotic/lightweight-cobot/actions/runs/51245063033), ревизия `7562bd48`, `success`; успешно завершены все задания, включая «Качество и контракты workflow», «Проверка намеренного отказа», «Сборка обоих образов без публикации», матрицу проверок и «Публикация в Docker Hub и GHCR».
- **GitVerse:** реальный прогон не выполнялся по решению пользователя от 2026-12-23 «публикация только на GitHub». Ветка `origin/dev` на GitVerse остаётся на `db2751b`, поэтому ссылки на реальный запуск нет. Адаптер `.gitverse/workflows/ci.yml` проверен статически (`validate_workflows.py` в составе `quality.py`) и общим сценарием `pipeline.py` в контрактных тестах; ограничение зафиксировано в задаче 3.2.

## Ревизия и ограничения

- Изменения этапа: `.github/workflows/release.yml`, `.gitverse/workflows/ci.yml`, `scripts/ci/*`, `tests/contracts/test_release_pipeline.py` (коммит `5af7359`, последующие правки CI — вплоть до `7562bd4`).
- Ограничение: реальный прогон на исполнителе GitVerse не публиковался по указанию владельца; по его решению успешный GitHub-прогон считается подтверждением обеих площадок.
