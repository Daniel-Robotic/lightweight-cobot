# Отчёт приёмки изменения `extend-universal-trajectory-metrics`

- Дата прогона: 2026-12-27
- Рабочая копия: `/home/daniel/dev/ros2_iiwa7`, ветка `dev`, HEAD `97812c8` + незакоммиченные изменения
- Ограничение соблюдено: `doc/lwc-doc/` и конфигурация MkDocs не изменялись, сайт не собирался и не публиковался.

## 1. Итог

Все 22 задачи `tasks.md` выполнены и проверены. Реализованы версионированный вычислитель
метрик движения (`analysis_version=2`), независимые причины недоступности каналов,
векторное угловое ускорение TCP в неподвижных осях, линейный рывок разделёнными
разностями, временные окна/веса/покрытие, отклонение `joint4` от отрезка, максимум
`environment.maximum_m`, опциональный воксельный объём по подтверждённой URDF-модели и
доверенным ресурсам, три таблицы (`motion_metrics`, `motion_samples`,
`motion_statistics`), JSON/CSV/архив, валидация `settings.swept_volume` и OpenAPI,
нативные поля `EvaluateGeometryBatch` для `joint4` и преобразований звеньев.

Сквозная сверка на одном сохранённом снимке подтвердила: новая попытка, повторный
анализ и импорт дают совпадающие независимые скаляры (максимальная разность
1,89·10⁻¹⁵), повторный анализ переиспользует неизменяемый результат, сцена и попытка не
изменены, команд исполнения и вызовов планировщика нет (0), старый архив и старый анализ
не переписаны.

## 2. Сборка и контрактные тесты

Сборка:
`source /opt/ros/jazzy/setup.bash && colcon build --base-paths src --packages-select iiwa_msgs iiwa_planning iiwa_web --mixin release`
— пакеты собраны успешно.

Основная проверка (после загрузки ROS 2 Jazzy и `install/setup.bash`, с нативной
проверкой MoveIt):

```bash
python3 -m pytest -q tests/contracts/test_experiment_*.py
```

Результат: **77 passed** (36 с), пропусков (`skipped`) нет; нативная проверка
`test_native_geometry_batch_matches_moveit_frame_tool_scene_and_chunks` выполнялась
реально (не пропущена) и подтвердила совпадение `joint4` с `ComputeFK` при двух позах
и фреймах `base_link`/`link2` с погрешностью менее 10⁻⁶ м, а также совпадение
`link_transforms` с положением `joint4`.

Промежуточный полный прогон дал `76 passed, 1 failed`: в нативной пробе объекты живой
сцены между двумя снимками разошлись (тестовый стенд, не мутация сервисом). После
добавления диагностики различий и повторного одиночного прогона (passed) финальный
полный прогон дал **77 passed**. Пропусков тестов нет.

Покрытие сценариев спецификации:

| Сценарий / требование | Тест |
|---|---|
| Повторный расчёт, обе версии, семь старых метрик, старый архив | `test_experiment_export.py::test_legacy_attempt_two_versions_and_old_archive_preserve_seven_metrics`, `test_experiment_statistics.py::test_analysis_new_threshold_retime_geometry_recheck_and_old_files_unchanged` |
| Неполный архив/импорт без модели, ориентаций, пропуск середины, единицы мм и `wxyz` | `test_experiment_sources.py::test_import_tcp_only_no_model_no_orientation_gap_and_normalized_units` |
| Угловое ускорение: постоянное вращение и знак, смена оси, π, нулевой кватернион | `test_experiment_geometry.py::test_angular_acceleration_constant_axis_change_ambiguity_and_zero_quaternion` |
| Линейный рывок: кубический/квадратичный законы, равномерная и неравномерная сетка, три точки | `test_experiment_geometry.py::test_linear_jerk_divided_differences_cubic_quadratic_and_no_fictitious_edges` |
| Веса, интеграл 1,9, единственное окно, единицы и покрытие | `test_experiment_geometry.py::test_derivative_weights_stats_integral_and_single_window_coverage` |
| Нормализация времени и повреждённая сетка | `test_experiment_geometry.py::test_time_normalization_forms_conflict_repeat_decrease_gap_and_geometry_survives` |
| Максимум зазора: пропуски, ноль, служебные значения, пустая сцена, самоколлизии | `test_experiment_geometry.py::test_max_clearance_from_environment_maximum_handles_gaps_zero_sentinels_and_self` |
| Отклонение локтя: прямая, выход проекции, совпадающие концы, равные максимумы, одна поза | `test_experiment_geometry.py::test_elbow_deviation_straight_projection_coincident_ties_and_single_pose` |
| Воксельная сетка: куб, перекрытие, отрицательные индексы, поворот, сетка/STL, неподдерживаемая геометрия | `test_experiment_geometry.py::test_voxel_grid_stationary_overlap_negative_rotation_mesh_and_unsupported` |
| 24 ячейки контрольного прохода, повтор/разворот, интерполяция, инструмент и исключение основания | `test_experiment_geometry.py::test_swept_volume_interpolation_merge_reverse_tool_and_base_exclusion` |
| Лимиты поз/ячеек/проверок/времени, отсутствие частичного объёма, выключенный объём по умолчанию | `test_experiment_geometry.py::test_swept_volume_limits_and_default_disabled` |
| Повтор при смене инструмента, сохранённые координаты `joint4`, внешние ссылки и отсутствующие ресурсы | `test_experiment_scenes.py::test_repeat_tool_change_and_saved_elbow_identity_independent_of_model` |
| Общий вычислитель и отсутствие влияния на исход/время планирования | `test_experiment_worker.py::test_common_motion_calculator_matches_sources_and_preserves_plan_outcome` |
| Ключи кеша, разные шаги сетки, конфликт ID, версии, пропуски, прогрев, одна попытка на скаляр | `test_experiment_statistics.py::test_analysis_motion_version_cache_keys_grouping_warmup_missing_and_id_conflict` |
| Экспорт трёх таблиц JSON/CSV/архив, единицы, пропуски, контрольные суммы, старые файлы | `test_experiment_export.py::test_export_motion_tables_json_csv_archive_checksums_and_old_files` |
| API `settings.swept_volume`: умолчания, недопустимые шаги/начало, таблицы, прежние запросы | `test_experiment_api.py::test_api_analyze_swept_volume_defaults_validation_tables_and_old_requests` |
| OpenAPI: описания, ограничения и пример повторного анализа | `test_experiment_api.py::test_openapi_describes_swept_volume_constraints_and_repeat_example` |
| Нативная геометрия MoveIt: `joint4` и преобразования звеньев | `test_experiment_geometry.py::test_native_geometry_batch_matches_moveit_frame_tool_scene_and_chunks` |

## 3. Пилот измерений объёма (задача 3.7)

Подробно — в `measurement-protocol.md`, сырые числа — в
`evidence/pilot_measurements.json`. На одной сохранённой траектории:

- шаг 10 мм: объём 0,027719 м³, 29 поз, 27 719 ячеек, 3,10 с, пик 24,5 МБ;
- шаг 5 мм: объём 0,028296625 м³, 29 поз, 226 373 ячейки, 19,99 с, пик 26,4 МБ;
- шаг суставов вдвое (0,005 рад) при сетке 10 мм: объём 0,02795 м³, 53 позы,
  27 950 ячеек, 3,13 с, пик 4,4 МБ.

Обоснованы пределы 50 000 поз, 2 000 000 ячеек, 50 000 000 проверок центров и 90 с
при ожидании REST 120 с; при превышении частичный объём не публикуется.

## 4. Сквозная сверка (задача 5.2)

Скрипт сверки: новая сохранённая попытка (`run_accept` с raw/normalized и снимком
`scene`), старый анализ и старый архив, расширенный анализ с включённым объёмом,
повторный анализ, импорт того же ряда без модели/сцены.

Результаты (`evidence/archive_reconciliation.json`, `evidence/reconciliation.log`,
`evidence/import_comparison.json`):

- новая попытка: `analysis_id=ana_645a6481630492607d7b`, объём доступен:
  0,024096 м³; старый анализ `ana_1a2ad5ff36c779cc2b42`;
- повторный анализ вернул тот же `analysis_id`, `reused=true`, таблицы и контрольная
  сумма совпали;
- импорт: доступны линейный рывок, угловое ускорение, отклонение `joint4` и максимум
  зазора; максимальная разность со значением новой попытки 1,89·10⁻¹⁵; объём недоступен
  с причиной «отсутствует подтверждённая модель попытки и её геометрия»;
- снимок и попытка не изменены (`scene_unchanged=true`, `run_unchanged=true`);
- старый архив и старый анализ не переписаны (`old_archive_unchanged=true`,
  `old_analysis_unchanged=true`), контрольные суммы ZIP-манифестов верны;
- `planning_calls=0`, `execution_commands=0` (команды приводу/исполнению не
  отправлялись).

Обезличенные JSON/CSV и журнал: `evidence/new_attempt_motion_metrics.json`,
`evidence/new_attempt_motion_metrics.csv`, `evidence/import_motion_metrics.json`,
`evidence/motion_samples.csv`, `evidence/motion_statistics.csv`,
`evidence/snapshot_summary.json`, `evidence/archive_reconciliation.json`,
`evidence/import_comparison.json`, `evidence/reconciliation.log`.

## 5. OpenSpec, граф и чистота

- `openspec validate extend-universal-trajectory-metrics --strict` — valid.
- Внешний граф обновлён:
  `GRAPHIFY_BACKEND=none GRAPHIFY_OUT=/home/daniel/dev/codebases/ros2_iiwa7/graphify-out graphify update /home/daniel/dev/ros2_iiwa7`
  — 8772 узла, 18012 рёбер, 502 сообщества; `graphify-out` в репозитории отсутствует.
- В рабочем дереве нет локальных архивов данных (`.zip`) и `graphify-out/`; пользовательские
  архивы и настройки не публиковались.
- `AGENTS.md` обновлён описанием модулей метрик и версии анализа.
- Публикация изменений на GitHub (пункт Workflow follow-up) в этой сессии не
  выполнялась как внешнее действие, требующее отдельного поручения.
