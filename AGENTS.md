# Инструкции для агентов

## Язык и конвенции
- Весь текст в проекте — на русском: комментарии, docstring'и, сообщения об ошибках и причинах отказа, описания интерфейсов, коммиты. Контрактные тесты проверяют кириллицу (`test_package_boundaries.py`, `test_robot_api.py`, `test_cobot_cli.py` и др.).
- Артефакты OpenSpec (`openspec/changes/*`) — на русском, структурные заголовки и SHALL/MUST — на английском (`openspec/config.yaml`). Навыки OpenSpec — в `.agents/skills/`.

## Сборка и запуск
- Окружение: Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic. Python-зависимости проверок ставит `scripts/ci/setup_ros.sh`.
- Сборка из корня (`iiwa_sunrise` исключён через `AMENT_IGNORE`):
  ```bash
  source /opt/ros/jazzy/setup.bash
  colcon build --base-paths src --packages-select iiwa_bringup
  source install/setup.bash
  ```
  Без `--packages-select` собирается всё. В CI используется `--mixin release`; mixin `release` создаёт `scripts/ci/setup_ros.sh`, без него `--mixin release` завершится ошибкой.
- ROS launch и установленные пакеты берут файлы из `install/`, а не из `src/`: после правок launch, YAML, URDF, миров Gazebo или CMake пересоберите затронутые пакеты и заново выполните `source install/setup.bash`.
- Корневой `cobot-setting.yaml` пакет `iiwa_config` устанавливает как `share/iiwa_config/config/setting.yaml` (профиль по умолчанию). Правка корня без пересборки `iiwa_config` не попадёт в `ros2 launch` и `cobot run`; `cobot rebuild` без `--symlink-install`/`--no-symlink-install` задаёт интерактивный вопрос.
- Ручной запуск симуляции: `ros2 launch iiwa_bringup iiwa.launch.py setting:="$PWD/cobot-setting.yaml" runtime_mode:=simulation runtime_viewer:=gui rviz:=true motion_manager:=true`. Для `rviz.launch.py` аргумент `setting:=...` обязателен. `motion_manager:=true` включает Motion Manager (штатный путь исполнения в симуляции).
- Пользовательский запуск: `cobot run local --simulate`, окна отдельно — `cobot gazebo` и `cobot rviz`. Закрытие окна не останавливает сервер; не добавляйте `Shutdown` в RViz-узел (`test_independent_lifetime`).

## Архитектура и границы
- `iiwa_bringup` — единственный владелец всех `*.launch.py` (контракт `test_package_boundaries.py` запрещает launch в других пакетах). Узлы собираются модулями `launch/supported/{description,moveit_nodes,rviz_nodes,motion_nodes,simulation_nodes}.py`.
- Назначение пакетов: `iiwa_config` — MoveIt, контроллеры, камеры, RViz, `tools.yaml`; `iiwa_description` — URDF и миры Gazebo; `iiwa_controller` — FRI и аппаратный интерфейс; `iiwa_planning` — Motion Manager и планирование (`planning_native` + Python); `iiwa_web` — FastAPI `/api/v1` на порту 8007 и MCP; `iiwa_msgs` — action/srv; `iiwa_utils` — чистая библиотека без импортов ROS-узлов и пакетов `iiwa_*` (проверяется контрактом).
- Метрики движения в `iiwa_planning/experiments`: общий вычислитель `motion.py` (нормализация `time_from_start_s` и ROS `time_from_start`, угловое ускорение TCP в неподвижных осях, линейный рывок разделёнными разностями, отклонение `joint4`, `environment.maximum_m`); `swept_volume.py` — опциональный объём по подтверждённой URDF-модели и доверенным ресурсам (примитивы и замкнутые STL, по умолчанию выключен, включается `settings.swept_volume.enabled=true`). Версия анализа `2`, таблицы `motion_metrics`, `motion_samples`, `motion_statistics`; нативные `EvaluateGeometryBatch` возвращает положение `joint4` и преобразования звеньев.
- Единый резолвер настроек — `iiwa_utils.setting_loader.build_settings`: приоритет CLI > корневой YAML > вложенный профиль, результат не записывается в файл. Не дублируйте разбор YAML в launch/CLI.
- В симуляции исполнение движения идёт только через Motion Manager: привод изолирован в отдельном `ROS_DOMAIN_ID`, `/move_action` и `/execute_trajectory` из RViz перенаправлены в него. Не добавляйте обходные публикации в контроллер — `test_motion_ownership.py` проверяет единого владельца и блокировку `LOCKED`.
- В REST `/api/v1` каждый запрос движения требует явных `pipeline` и `planner` (автовыбор запрещён), пространственные цели — `frame_id`; долгие операции возвращают 202 и `task_id`.
- Старая браузерная сцена и прежний симулятор удалены. Контракты запрещают возвращать `iiwa_visualization`, старые модули симуляции и маршруты без `/api/v1`.

## Тесты и проверки
- Одиночный pytest после сборки и `source install/setup.bash`:
  ```bash
  source /opt/ros/jazzy/setup.bash && source install/setup.bash
  python3 -m pytest -q tests/contracts/test_native_viewers.py::test_rviz_node_receives_moveit_kinematics_and_joint_limits
  ```
- Все контракты: `cobot test` (профили — `cobot test --list-profiles`, запуск — `cobot test --profile <имя>`). `cobot test` сам подгружает ROS и `install/`; прямой `pytest` без `source` не увидит ROS-пакеты.
- Часть контрактов (`test_package_boundaries.py`, `test_runtime_settings.py`, `test_motion_ownership.py` и др.) сама собирает пакеты colcon во временный префикс и поднимает реальный Gazebo/MoveIt/Docker — они долгие, запускайте точечно.
- CI-наборы: `python3 scripts/ci/check.py --suite <suite>` (список и состав — в `scripts/ci/check.py`). Изменения workflow проверяйте `python3 scripts/ci/quality.py`: он проверяет Python, shell, `.github/workflows/*` и `.gitverse/workflows/ci.yml` (нужен PyYAML).
- Контракты читают корневой `cobot-setting.yaml` как эталон: например, `test_native_only` ждёт `runtime.viewer: headless`. Локальные GUI-правки корня ломают такие тесты — не коммитьте их и не меняйте тест под локальную настройку.

## Актуальность инструкций и граф кода
- Всегда обновляйте этот `AGENTS.md`, если меняются архитектура, границы пакетов, команды сборки/запуска/проверок, конвенции или подводные камни: правка кода без актуализации инструкций считается незавершённой.
- Graphify установлен глобально (`uv tool install graphifyy`, бинарь `~/.local/bin/graphify`), интеграция OpenCode — в `~/.config/opencode/skills/graphify` и `~/.config/opencode/plugins/graphify.js`.
- Граф кода этого репозитория хранится вне репозитория: `/home/daniel/dev/codebases/ros2_iiwa7/graphify-out/` (`graph.json`, `GRAPH_REPORT.md`, `graph.html`). Для вопросов об архитектуре и связях сначала обращайтесь к графу: `graphify query "..." --graph /home/daniel/dev/codebases/ros2_iiwa7/graphify-out/graph.json` или точечно `graphify def|callers|callees|outline ... --graph ...`.
- После изменений кода обновляйте граф без LLM: `GRAPHIFY_BACKEND=none GRAPHIFY_OUT=/home/daniel/dev/codebases/ros2_iiwa7/graphify-out graphify update /home/daniel/dev/ros2_iiwa7` (после удаления кода с уменьшением графа — с `--force`). Не создавайте `graphify-out/` в корне репозитория.

## Подводные камни
- `LANG/LC_NUMERIC=ru_RU.UTF-8` ломает RViz/MoveIt: Qt включает десятичную запятую, и ROS 2 YAML-парсер читает дробные параметры (`0.005`, `2.97`) как строки. `make_rviz_nodes` принудительно задаёт `LC_NUMERIC=C`; при ручных запусках RViz с MoveIt тоже выставляйте `LC_NUMERIC=C`. В RViz передавайте `robot_description_kinematics` и `joint_limits` словарями, а не путями к YAML (`test_rviz_node_receives_moveit_kinematics_and_joint_limits`).
- Контракт `test_new_code_comments_docstrings_and_interface_descriptions_are_russian` проверяет комментарии/docstring'и ключевых модулей `iiwa_bringup` и `iiwa_utils`, а также описания в `iiwa_msgs`.
- Документация: MkDocs Material в `doc/lwc-doc`, русские страницы `*.md` и английские зеркала `*.en.md`; сборка — `mkdocs build` из `doc/lwc-doc` (зависимости — в `.github/workflows/docs.yml`).
