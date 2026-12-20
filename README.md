# Lightweight Cobot

<p align="center">
  <strong>Русский</strong> · <a href="README_en.md">English</a>
</p>

**Lightweight Cobot (LWC)** — открытая система управления коллаборативным роботом **KUKA LBR iiwa 7 R800** на базе ROS 2. Проект объединяет работу с физическим роботом через FRI и `ros2_control`, цифровой двойник в Gazebo, планирование движений MoveIt 2, визуализацию в RViz и Foxglove, а также REST API и MCP для внешних приложений и AI-агентов.

<table>
  <tr>
    <th align="center">LBR IIWA 7 R800</th>
  </tr>
  <tr>
    <td align="center">
      <img src="https://raw.githubusercontent.com/lbr-stack/lbr_fri_ros2_stack/jazzy/lbr_fri_ros2_stack/doc/img/foxglove/iiwa7_r800.png" alt="LBR IIWA 7 R800" width="300">
    </td>
  </tr>
</table>

## Какие задачи решает проект

- Даёт единый программный стек для физического робота и симуляции без дублирования управляющего кода.
- Подключает KUKA Sunrise Cabinet к ROS 2 через FRI и предоставляет стандартные интерфейсы `ros2_control`.
- Выполняет суставные и декартовы движения с помощью MoveIt 2, OMPL и Pilz.
- Упрощает установку, настройку, сборку и запуск через CLI `cobot`.
- Хранит основные параметры робота, инструментов и сервисов в одном файле `cobot-setting.yaml`.
- Предоставляет средства мониторинга и интеграции через RViz, Foxglove, HTTP/WebSocket API и MCP.

## Возможности

| Компонент | Назначение |
|---|---|
| Физический робот | Управление KUKA LBR iiwa 7 R800 через FRI и `ServerFriRos2` |
| Цифровой двойник | Симуляция робота, инструментов и окружения в Gazebo |
| Планирование | Суставные и декартовы траектории через MoveIt 2 |
| Управление | `ros2_control`, ROS 2 actions/services, REST API и MCP |
| Наблюдение | RViz, Foxglove и состояние системы через веб-интерфейс |
| Инфраструктура | Локальное окружение или Docker, единый CLI и централизованная конфигурация |

## Совместимость

| Компонент | Поддерживаемая версия |
|---|---|
| Операционная система | **Ubuntu 24.04 LTS** — подтверждённая ОС для нативной установки |
| ROS 2 | Jazzy |
| Gazebo | Harmonic |
| Python для CLI | 3.11 |
| KUKA Sunrise OS | 1.16 |
| KUKA FRI | 1.16 |

Docker можно использовать как альтернативную среду на совместимом Linux-хосте. Полноценная работа проекта на Windows и macOS не заявлена. Sunrise Workbench используется отдельно для подготовки и синхронизации проекта контроллера KUKA.

## Репозитории и документация

| Ресурс | Ссылка |
|---|---|
| Основной репозиторий | [GitVerse](https://gitverse.ru/daniel-robotics/lightweight-cobot) |
| Зеркало | [GitHub](https://github.com/Daniel-Robotic/lightweight-cobot) |
| Онлайн-документация | [GitVerse Pages](https://daniel-robotics.gitverse.site/lightweight-cobot/) |
| Зеркало документации | [GitHub Pages](https://daniel-robotic.github.io/lightweight-cobot/) |

Подробные инструкции начинаются со страницы [«Обзор»](doc/lwc-doc/docs/getting-started/index.ru.md). Исходные тексты документации находятся в `doc/lwc-doc/docs`.

## Быстрый старт

### Требования

- Ubuntu 24.04 LTS;
- доступ в интернет;
- права `sudo`;
- физический KUKA LBR iiwa 7 R800 либо компьютер для работы только с симулятором.

### Установка CLI

Запустите установщик:

```bash
curl -fsSL https://gitverse.ru/api/repos/daniel-robotics/lightweight-cobot/raw/branch/master/install.sh | bash
```

Установщик проверит базовые инструменты, установит Docker, `uv` и Python 3.11 при необходимости, склонирует проект в `~/.lwc` и установит CLI `cobot`. Каталог можно изменить переменной `COBOT_INSTALL_DIR`.

Откройте новый терминал или обновите окружение оболочки, затем запустите мастер первоначальной настройки:

```bash
cobot setup
```

Мастер последовательно предложит запустить локальную документацию, настроить `cobot-setting.yaml` и выбрать среду сборки: нативный ROS 2 или Docker.

### Только симуляция

Откройте два терминала под одним пользователем. В первом запустите сервер:

```bash
cobot run local --simulate
```

По умолчанию окон нет. Во втором терминале подключите любое окно или оба:

```bash
cobot gazebo
cobot rviz
cobot status
```

Для автозапуска: `cobot run --gui`, `cobot run --rviz` или оба ключа. Для Docker — `cobot run docker --simulate --gui --rviz`; клиентские контейнеры используют авторизованный X11/XWayland. Закрытие окна не останавливает сервер. `--headless` запрещает только автозапуск, `--no-api` не влияет на окна. Ключ `--web` удалён, прежние `viewer: web` и `visualization` замените на `runtime.viewer: headless` и `runtime.rviz: false`. Настройки API `web.*` сохранены. [Подробности и диагностика](tests/performance/replace-browser-viewer/README.md).

### Физический робот

Перед первым запуском подготовьте контроллер и программу `ServerFriRos2` по инструкции [«Настройка SunriseWorkbench»](doc/lwc-doc/docs/getting-started/sunrise-setup.ru.md). Проверьте сеть KONI/KLI, IP-адреса, период FRI, выбранный инструмент и его Load Data.

После настройки запустите:

```bash
cobot run --real
```

В этом режиме доступен RViz, но не Gazebo GUI. Подробное описание серверной программы приведено на странице [ServerFriRos2](doc/lwc-doc/docs/sunrise/kuka/programs/server-fri-ros2.ru.md).

## Основные команды

| Команда | Назначение |
|---|---|
| `cobot setup` | Первоначальная настройка документации, робота и среды сборки |
| `cobot robot-setup` | Интерактивное изменение `cobot-setting.yaml` |
| `cobot local-setup` | Установка ROS 2 Jazzy и локальная сборка workspace |
| `cobot docker-setup` | Загрузка или сборка Docker-образов |
| `cobot run` | Запуск по настройкам без вопросов; для меню добавьте `--interactive` |
| `cobot gazebo`, `cobot rviz` | Подключить окно к работающему экземпляру |
| `cobot status`, `cobot doctor`, `cobot logs --window gazebo` | Состояние, диагностика и журнал |
| `cobot restart`, `cobot stop` | Восстановить параметры старта или остановить экземпляр |
| `cobot rebuild` | Пересборка ROS 2 workspace |
| `cobot clean` | Удаление артефактов `build`, `install` и `log` |
| `cobot update` | Обновление проекта и переустановка CLI |
| `cobot --help` | Полный список доступных команд |

## REST API /api/v1

В симуляции `cobot run local --simulate` запускает Motion Manager (`motion_manager:=true`) и REST API на `http://127.0.0.1:8007` (адрес и порт задаются в `web.host` и `web.port`). Все величины заданы в SI: метры, радианы, секунды. Ориентация TCP задаётся углами KUKA ABC (ZYX: A — рыскание, B — тангаж, C — крен) в радианах. Для пространственных целей обязателен `frame_id` (`base_link` или `world`). В каждом запросе движения обязательны явные `pipeline` и `planner`; автовыбор запрещён. Рабочие идентификаторы этого проекта: `pilz_industrial_motion_planner/PTP`, `pilz_industrial_motion_planner/LIN`, `pilz_industrial_motion_planner/CIRC`, `pilz_industrial_motion_planner/SEQUENCE`, `ompl/RRTConnect`, `chomp/CHOMP`, `stomp/STOMP`. Актуальный список — `GET /api/v1/planners` или `GET /api/v1/planners/pipelines`; полная схема — `/openapi.json` и `/docs`.

```bash
BASE=http://127.0.0.1:8007
```

### Состояние, суставы, поза и планировщики

```bash
curl -s "$BASE/api/v1/system/health"
curl -s "$BASE/api/v1/motion/status"
curl -s "$BASE/api/v1/robot/joints"
curl -s "$BASE/api/v1/robot/pose?frame_id=base_link"
curl -s "$BASE/api/v1/planners/pipelines"
```

### Суставное движение

Обязательные поля: `joints` (семь положений `joint1…joint7` в радианах в фиксированном порядке), `pipeline`, `planner`, `mode`. Масштабы `velocity_scale` и `acceleration_scale` задаются в диапазоне `(0, 1]`. Пример ниже планирует и исполняет движение к рабочей позе `work`:

```bash
curl -s -X POST "$BASE/api/v1/motion/joints" \
  -H 'Content-Type: application/json' \
  -d '{
    "joints": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
    "pipeline": "pilz_industrial_motion_planner",
    "planner": "PTP",
    "velocity_scale": 0.2,
    "acceleration_scale": 0.1,
    "mode": "plan_and_execute"
  }'
```

Ответ HTTP 202: `{"task_id":"task-...","state":"queued"}`. Для `mode: "plan_only"` робот не двигается, а в результате сохраняются `plan_id` и `trajectory_id`; для `mode: "plan_and_execute"` движение исполняется только Motion Manager.

### Декартова поза TCP

`target` содержит `x`, `y`, `z` в метрах и `a`, `b`, `c` — KUKA ABC (ZYX) в радианах; `frame_id` обязателен. Пример проверяет достижимость позы планировщиком OMPL без движения (`plan_only`):

```bash
curl -s -X POST "$BASE/api/v1/motion/pose" \
  -H 'Content-Type: application/json' \
  -d '{
    "target": {"x": 0.05, "y": 0.0, "z": 1.2, "a": 0.0, "b": 0.0, "c": 0.0},
    "frame_id": "base_link",
    "pipeline": "ompl",
    "planner": "RRTConnect",
    "velocity_scale": 0.2,
    "acceleration_scale": 0.1,
    "mode": "plan_only"
  }'
```

Для линейного движения к достижимой позе используйте `pipeline: "pilz_industrial_motion_planner"` и `planner: "LIN"`, для обхода препятствий — `ompl/RRTConnect`.

### Ожидание задачи

`POST /api/v1/motion/*` возвращает HTTP 202 с `task_id`; это постановка в очередь, а не завершение движения. Опрашивайте задачу и читайте отдельный результат:

```bash
TASK_ID=task-0123456789ab
curl -s "$BASE/api/v1/tasks/$TASK_ID"
curl -s "$BASE/api/v1/tasks/$TASK_ID/result"
```

Состояния задачи: `queued`, `running`, `stopping`, `cancel_requested`, затем терминальные `succeeded`, `failed` или `canceled`. Пока задача не завершена, `/result` возвращает HTTP 409 `TASK_NOT_FINISHED`. После `succeeded` в результате есть `plan_id` и `trajectory_id`; при `failed` — машинный `code` и русское `message`.

### Останов и блокировка

```bash
curl -s -X POST "$BASE/api/v1/motion/stop" -H 'Content-Type: application/json' -d '{"reason": "Останов оператором"}'
curl -s -X POST "$BASE/api/v1/motion/stop-and-lock" -H 'Content-Type: application/json' -d '{"reason": "Блокировка движения"}'
curl -s -X POST "$BASE/api/v1/motion/reset" -H 'Content-Type: application/json' -d '{"reason": "Снятие блокировки после проверки"}'
```

`stop` выполняет контролируемый останов, `stop-and-lock` переводит Motion Manager в `LOCKED`, а `reset` снимает `LOCKED`/`FAULT` только после проверки контроллеров и покоя. В состоянии `LOCKED` любые запросы движения, включая MoveIt и топик Foxglove, отклоняются с русской причиной.

## MoveIt, RViz и Foxglove

Коллизии стола, шкафа управления и верхней D455 отображаются в RViz как зелёная полупрозрачная геометрия сцены. В окне RViz включите отображение `MotionPlanning` и раскройте `Scene Geometry`: `Show Scene Geometry` должен быть включён, а `Scene Color`/`Scene Alpha` задают цвет и прозрачность. `Show Robot Collision` в разделе `Scene Robot` дополнительно показывает собственные коллизии звеньев робота; вкладка `Scene Objects` панели MotionPlanning служит для добавления и удаления объектов сцены. При подключении RViz узел симуляции публикует полный снимок мира, поэтому статика видна и в поздно открытом окне.

В симуляции `cobot run local --simulate` (а также при явном `motion_manager:=true`) контроллер `iiwa_arm_controller` находится в изолированном домене привода. MoveIt `MoveItSimpleControllerManager` настроен в `src/iiwa_config/config/moveit/moveit_controllers.yaml` на высокоуровневый action `control_msgs/action/FollowJointTrajectory` с именем `/motion/follow_joint_trajectory`. Поэтому `/move_action` (Plan & Execute в RViz) и `/execute_trajectory` (Execute в RViz) работают через Motion Manager: цель проходит проверки владения, блокировки, лимитов, старта, сцены, коллизий и инструмента, а команда уходит контроллеру только через единый внутренний шлюз. Отмена цели и останов идут через контролируемый останов. Для профиля без Motion Manager (физический FRI и симуляция с `motion_manager:=false`) сохранён прямой профиль `moveit_controllers_direct.yaml`.

Низкоуровневый топик `/iiwa_arm_controller/joint_trajectory` и прямой action `/iiwa_arm_controller/follow_joint_trajectory` намеренно отсутствуют в публичном графе: публикация в старый топик из Foxglove ничего не двигает, потому что у него нет подписчика, а контроллер изолирован. Это инвариант единоличного владения движением Motion Manager.

Для управления из Foxglove Studio подключитесь к `ws://127.0.0.1:8765` (порт `foxglove.port`) и публикуйте сообщение типа `trajectory_msgs/msg/JointTrajectory` в высокоуровневый топик Motion Manager `/motion/joint_trajectory`. Одна точка трактуется как суставная цель: Motion Manager планирует её штатным планировщиком (`pilz_industrial_motion_planner/PTP` с Ruckig и проверками лимитов, старта, сцены и коллизий) и исполняет через шлюз. `time_from_start` одной точки проверяется на неотрицательность и конечность, но фактическую длительность задаёт планировщик. Точный формат JSON одной точки (позиции в радианах):

```json
{
  "header": {"frame_id": "", "stamp": {"sec": 0, "nanosec": 0}},
  "joint_names": ["joint1", "joint2", "joint3", "joint4", "joint5", "joint6", "joint7"],
  "points": [
    {
      "positions": [0.0, 0.0, 0.0, -1.57, 0.0, 1.57, 0.0],
      "time_from_start": {"sec": 4, "nanosec": 0}
    }
  ]
}
```

Если нужно задать явную траекторию, опубликуйте не менее двух точек с строго возрастающим `time_from_start`; первая точка должна совпадать с текущим положением суставов, а положение каждой точки содержит семь значений `joint1…joint7` в радианах. Траектория проходит проверки структуры, времени, лимитов, старта, сцены и коллизий (`/planning/trajectory_validate`) и исполняется только через Motion Manager. Для траектории без `velocities`/`accelerations` время между точками должно укладываться в безопасные оценки скорости и ускорения, иначе запрос отклоняется с русской причиной. Непустые `velocities`/`accelerations` в одноточечном сообщении отклоняются. Отказы и блокировка не двигают робота; причина пишется в журнал Motion Manager строкой `Траектория /motion/joint_trajectory отклонена [КОД]: причина`, а состояние доступно в `/motion/state`.

## Документация локально

Для локального просмотра необходим Docker.

```bash
cobot doc-setup
```

По умолчанию сайт будет доступен по адресу [http://localhost:8000](http://localhost:8000). Исходные Markdown-файлы отслеживаются автоматически.

| Команда | Назначение |
|---|---|
| `cobot doc-setup` | Запустить локальный сервер документации |
| `cobot doc-setup build` | Собрать статический сайт и единый PDF в `doc/lwc-doc/site` |
| `cobot doc-setup rebuild` | Пересобрать Docker-образ и перезапустить сервер |
| `cobot doc-setup down` | Остановить локальный сервер |

Онлайн-версия доступна на [GitVerse Pages](https://daniel-robotics.gitverse.site/lightweight-cobot/), зеркало — на [GitHub Pages](https://daniel-robotic.github.io/lightweight-cobot/).

## Пакеты

| Пакет | Описание |
|---|---|
| `iiwa_bringup` | Launch-файлы: симуляция Gazebo, реальный робот через FRI, MoveIt и RViz |
| `iiwa_config` | Конфигурационные файлы: MoveIt, контроллеры ros2_control, кинематика и общие параметры |
| `iiwa_controller` | Hardware interface: управление суставами в реальном времени через FRI |
| `iiwa_description` | URDF/XACRO описание робота и конфигурация мира Gazebo |
| `iiwa_msgs` | ROS 2 интерфейсы: action-сообщения для движения по суставам и в декартовых координатах, сервисы именованных поз |
| `iiwa_planning` | Планирование движения: C++ и Python узлы на базе MoveIt 2 (OMPL, Pilz, moveit_py) |
| `iiwa_utils` | Утилиты системы: загрузка конфигурации, спавн объектов и камер в Gazebo, конвертация данных |
| `iiwa_web` | REST API, WebSocket и MCP для мониторинга и внешнего управления |

Java-программы для KUKA Sunrise Cabinet находятся отдельно в `src/iiwa_sunrise` и не входят в сборку colcon.

## Безопасность

Перед отправкой команд на физический робот проверьте рабочую область, ограничения суставов, активный инструмент, модель нагрузки и выбранный режим управления. LWC не заменяет штатные средства безопасности KUKA, оценку рисков роботизированной ячейки и контроль оператора.

## Лицензия

Проект распространяется по лицензии [Apache License 2.0](LICENSE).

## Цитирование

Если вы используете проект в исследовании или разработке, укажите ссылку на репозиторий:

```bibtex
@software{lightweight_cobot_2026,
  author  = {Грабарь, Даниил},
  title   = {Lightweight Cobot: ROS 2 stack for KUKA LBR IIWA 7},
  year    = {2026},
  url     = {https://gitverse.ru/daniel-robotics/lightweight-cobot}
}
```

---

## Благодарности

| Организация | Примечание |
|---|---|
| [Комсомольский-на-Амуре государственный университет](https://knastu.ru/) | Исследования проводились на базе КнАГУ |
| [Российский научный фонд](https://rscf.ru/) | Работа выполнена при поддержке Российского научного фонда |
