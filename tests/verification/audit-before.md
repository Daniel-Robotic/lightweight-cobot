# Аудит состава проверок до изменения

- Дата: 2026-12-23
- Ревизия: `7562bd48c5bf1ff8671adf129fe4f7b1a1615622`
- Команда сбора: `source /opt/ros/jazzy/setup.bash && source install/setup.bash && python3 -m pytest --collect-only -q tests`
- Результат: `182 tests collected in 2.54s`; список ID: `tests/verification/collected.txt`
- Профили `cobot test --list-profiles`: `tests/verification/profiles.txt`

## Коллекция

- Всего собрано: 182; вне `tests/contracts`: 2 (`tests/system/...`).
- В чистой ревизии отсутствуют `extend-planner-benchmark-data` и модули `src/iiwa_planning/iiwa_planning/experiments`; 60 локальных экспериментов из снимка аудита не собираются.

## Матрица `scripts/ci/check.py`

| Набор | Случаев |
|---|---:|
| headless-moveit | 2 |
| cameras | 5 |
| api | 22 |
| cli | 28 |
| planner-ompl | 2 |
| planner-pilz | 2 |
| planner-other | 4 |
| native | 16 |
| release-pipeline | 21 |

- Объединение 9 наборов: 101 из 182.
- Не выбрано матрицей: 81 случаев.
- Обе матрицы GitHub и GitVerse используют только 8 наборов: `release-pipeline` в матрицу не входит.

### Не входит в матрицу `check.py`

| Файл | Случаев |
|---|---:|
| `tests/contracts/test_api_docs.py` | 2 |
| `tests/contracts/test_container_runtime.py` | 11 |
| `tests/contracts/test_controlled_stop.py` | 8 |
| `tests/contracts/test_gazebo_runtime.py` | 5 |
| `tests/contracts/test_motion_ownership.py` | 11 |
| `tests/contracts/test_moveit_planning.py` | 2 |
| `tests/contracts/test_package_boundaries.py` | 6 |
| `tests/contracts/test_robot_workspace.py` | 5 |
| `tests/contracts/test_runtime_settings.py` | 4 |
| `tests/contracts/test_simulation_scene.py` | 10 |
| `tests/contracts/test_system_verification.py` | 5 |
| `tests/contracts/test_trajectory_store.py` | 3 |
| `tests/contracts/test_webots_free_runtime.py` | 7 |
| `tests/system/test_emergency_feedback_loss.py` | 1 |
| `tests/system/test_integration_profile.py` | 1 |

## Профили `cobot test`

| Профиль | Случаев |
|---|---:|
| contract | 180 |
| settings | 4 |
| state | 2 |
| cli | 28 |
| ros | 79 |
| native | 9 |
| container | 12 |
| robustness | 5 |
| emergency | 1 |
| integration | 2 |
| all | 140 |

- Профиль по умолчанию `contract` включает только `tests/contracts` (180 случаев) и не включает 2 системных сценария `tests/system`.
- Профиль `all` включает 140 случаев.

## Вывод для задачи 1.2

Свежая коллекция совпадает с числом 182 из аудита; добавленные локально 60 экспериментов в чистой ревизии отсутствуют. Старые матрицы покрывают только часть коллекции, а `release-pipeline` и системные тесты требуют включения в новый общий план.
