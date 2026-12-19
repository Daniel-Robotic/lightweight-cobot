# План реализации: Версионированный REST API

Вход: этапы 06,08,09,10,11. Прочитать `../../ROADMAP.md`, `design.md`, `specs/robot-api/spec.md`. Рабочая область: src/iiwa_web/iiwa_web, src/iiwa_config/config/api_endpoints.yaml, src/iiwa_msgs.

## 1. Контракт до реализации

- [x] 1.1 Добавить в `tests/contracts/test_robot_api.py` проверку «Контракт v1»: клиент вызывает старый /robot/pose и новый /api/v1/robot/pose → первый получает 404, второй возвращает позу TCP с фреймом и временем при наличии ROS.
- [x] 1.2 Добавить в `tests/contracts/test_robot_api.py` проверку «Задачи»: отменено выполняющееся перемещение → API не выдаёт canceled до подтверждения остановки, потеря ROS возвращает явную ошибку.
- [x] 1.3 Добавить в `tests/contracts/test_robot_api.py` проверку «Приоритет»: в LOCKED поступает исполнение и чтение телеметрии → исполнение получает 409 MOTION_LOCKED, чтение доступно.
- [x] 1.4 Добавить в `tests/contracts/test_robot_api.py` проверку «Потоки»: один медленный клиент отключается → остальные получают свежие данные, отставшие кадры не накапливаются, потеря Servo приводит к остановке.
- [x] 1.5 Запустить `python3 -m pytest -q tests/contracts/test_robot_api.py` в изолированном тестовом окружении. Подтвердить ожидаемые отказы по контракту, а не по отсутствию инфраструктуры.

## 2. Реализация

- [x] 2.1 Закрепить весь каталог методов ниже контрактными тестами и схемами OpenAPI.
- [x] 2.2 Связать запросы и отмену с ROS actions, сервисами и темами без прямой публикации приводам.
- [x] 2.3 Реализовать WebSocket телеметрии, кадров и Servo с ограниченной очередью и контролем давности.
- [x] 2.4 Удалить старые роутеры и проверить ошибки, обрыв связи и повтор stop.
- [x] 2.5 Проверить успешный ответ и отрицательный сценарий для группы `system` GET health, status, version, mode, diagnostics
- [x] 2.6 Проверить успешный ответ и отрицательный сценарий для группы `robot` GET state, joints, velocities, efforts, pose, limits, frames, controllers
- [x] 2.7 Проверить успешный ответ и отрицательный сценарий для группы `motion` POST joints, pose, relative, named, cartesian, circular, sequence, parallel, stop, stop-and-lock, reset; GET status, stop/status
- [x] 2.8 Проверить успешный ответ и отрицательный сценарий для группы `planners` GET ., pipelines, {id}, {id}/parameters, {id}/capabilities
- [x] 2.9 Проверить успешный ответ и отрицательный сценарий для группы `kinematics` POST fk, ik, reachability, jacobian, singularity, transform
- [x] 2.10 Проверить успешный ответ и отрицательный сценарий для группы `servo` POST start, stop, joints, twist, pose; GET status
- [x] 2.11 Проверить успешный ответ и отрицательный сценарий для группы `trajectories` GET ., {id}, {id}/export; POST import, {id}/validate, {id}/smooth, {id}/retime, {id}/execute; DELETE {id}
- [x] 2.12 Проверить успешный ответ и отрицательный сценарий для группы `scene` GET objects; POST objects, attach, detach, collision; PUT и DELETE objects/{id}
- [x] 2.13 Проверить успешный ответ и отрицательный сценарий для группы `simulation` GET status, objects; POST pause, resume, reset, step, speed, objects; PUT и DELETE objects/{id}
- [x] 2.14 Проверить успешный ответ и отрицательный сценарий для группы `cameras` GET ., {id}/status, {id}/rgb, {id}/depth, {id}/points, {id}/info, {id}/pose; POST {id}/enable, {id}/disable
- [x] 2.15 Проверить успешный ответ и отрицательный сценарий для группы `tools` GET ., active, {id}, {id}/tcp
- [x] 2.16 Проверить успешный ответ и отрицательный сценарий для группы `positions` GET ., {name}; POST ., capture; PUT и DELETE {name}
- [x] 2.17 Проверить успешный ответ и отрицательный сценарий для группы `benchmarks` POST run; GET ., {id}, {id}/export
- [x] 2.18 Проверить успешный ответ и отрицательный сценарий для группы `tasks` GET ., {id}, {id}/result; POST {id}/cancel

## 3. Приёмка

- [x] 3.1 Повторить `python3 -m pytest -q tests/contracts/test_robot_api.py`: все сценарии проходят без пропусков. Приложить фактические результаты к отчёту этапа.
- [x] 3.2 Выполнить профильную проверку 12 из `../../ROADMAP.md` и общие проверки границ. Сверить изменения с контрактами потребителей.
- [x] 3.3 Зафиксировать проверенные файлы этапа отдельным коммитом «Версионированный REST API» и указать ревизию, ограничения и результат в журнале перехода.
