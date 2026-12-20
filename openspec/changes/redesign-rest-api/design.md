# Design

## Context

Маршруты YAML и ручные обработчики дублируют управление ROS и не дают общей модели задач. Этап 12: Версионированный REST API. Входные этапы: 06,08,09,10,11. См. `../../ROADMAP.md`.

## Goals / Non-Goals

**Цель:** Заменить старые маршруты на /api/v1 и потоковую передачу.

**Вне области:** изменения `src/iiwa_controller`, `src/iiwa_sunrise`, `doc/`, команды физическому оборудованию и допуск новых функций на стенд.

## Decisions

Разделить FastAPI на маршрутизаторы по областям и единый асинхронный ROS-мост. Удалить старые пути без алиасов. Долгие операции возвращают 202 и task_id, UUID задачи хранит ROS-владелец. Статусы queued/running/succeeded/failed/canceled, результат доступен отдельно. Ошибка: success=false, error.code, error.message и task_id при наличии. 422 — вход, 404 — ресурс, 409 — конфликт, 503 — недоступность. Единицы SI, ABC в радианах ZYX, frame_id обязателен для пространственных целей. Схемы и примеры OpenAPI на русском.

Затрагиваемые компоненты: src/iiwa_web/iiwa_web, src/iiwa_config/config/api_endpoints.yaml, src/iiwa_msgs.

### Каталог `/api/v1`

Метод действует до следующего метода в строке. Суффиксы относительны группе, `.` означает саму группу. Для каждой операции задать схему входа, результата, ошибок и привязку ROS в тестах. Идентификаторы не являются путями файлов.

- `system` GET health, status, version, mode, diagnostics
- `robot` GET state, joints, velocities, efforts, pose, limits, frames, controllers
- `motion` POST joints, pose, relative, named, cartesian, circular, sequence, parallel, stop, stop-and-lock, reset; GET status, stop/status
- `planners` GET ., pipelines, {id}, {id}/parameters, {id}/capabilities
- `kinematics` POST fk, ik, reachability, jacobian, singularity, transform
- `servo` POST start, stop, joints, twist, pose; GET status
- `trajectories` GET ., {id}, {id}/export; POST import, {id}/validate, {id}/smooth, {id}/retime, {id}/execute; DELETE {id}
- `scene` GET objects; POST objects, attach, detach, collision; PUT и DELETE objects/{id}
- `simulation` GET status, objects; POST pause, resume, reset, step, speed, objects; PUT и DELETE objects/{id}
- `cameras` GET ., {id}/status, {id}/rgb, {id}/depth, {id}/points, {id}/info, {id}/pose; POST {id}/enable, {id}/disable
- `tools` GET ., active, {id}, {id}/tcp
- `positions` GET ., {name}; POST ., capture; PUT и DELETE {name}
- `benchmarks` POST run; GET ., {id}, {id}/export
- `tasks` GET ., {id}, {id}/result; POST {id}/cancel

Сначала регистрировать статические пути. Пример POST `/api/v1/motion/pose`:

```json
{"target":{"x":0.4,"y":0.2,"z":0.5,"a":0,"b":1.57,"c":0},"frame_id":"base_link","pipeline":"pilz","planner":"LIN","velocity_scale":0.2,"acceleration_scale":0.1,"mode":"plan_only"}
```

Масштабы в (0,1]. Ответ `202 {"task_id":"…","state":"queued"}`. Результат планирования содержит trajectory_id. Передача на исполнение только по POST trajectories/{id}/execute или явным plan_and_execute при одиночном выборе. stop/stop-and-lock не требуют ID, reset движения не сбрасывает мир. Конфликт блокировки: 409 MOTION_LOCKED. Статус содержит состояние, признак блокировки и причину сбоя. Режим оборудования отклоняет операции симуляции.

WebSocket под `/api/v1/ws/`: telemetry, cameras/{id}/{stream}, servo. Кадры содержат stamp, frame_id, размер и кодировку; RGB PNG, глубина float32 в метрах и точки XYZ float32 с описанием порядка байтов. Поток Servo проверяет порядковый номер и срок действия. Утрата соединения не отменяет защёлку. ROS-владелец управляет остановом даже при отказе HTTP.


## Risks / Trade-offs

Критический случай: один медленный клиент отключается. Условие приёмки: остальные получают свежие данные, отставшие кадры не накапливаются, потеря Servo приводит к остановке.
Переход выполняется изолированно в dev. При нарушении контракта остановить приёмку, сохранить диагностику и вернуть совместимый комплект кода и профиля предыдущего этапа, не переключая режим оборудования.
