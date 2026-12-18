# iiwa_simulation — управление миром Gazebo и препятствиями

Узел `iiwa_simulation` — единственный владелец отображения Gazebo entity ID ↔
стабильный ID препятствия и синхронизации сцены с MoveIt Planning Scene.
Он работает только в симуляционном профиле; в физическом режиме (`mode=real`)
любые операции изменения отклоняются кодом `SIMULATION_DISABLED` с русской
причиной.

## Подключение в launch и мосты

В симуляционном профиле `iiwa_bringup` запускает `ros_gz_bridge` с
изолированными именами ROS-сервисов мира:

- `/world/<world>/control` → `/gazebo_bridge/<world>/control` (`ControlWorld`);
- `/world/<world>/create` → `/gazebo_bridge/<world>/create` (`SpawnEntity`);
- `/world/<world>/remove` → `/gazebo_bridge/<world>/remove` (`DeleteEntity`);
- `/world/<world>/set_pose` → `/gazebo_bridge/<world>/set_pose` (`SetEntityPose`);
- `/world/<world>/pose/info` → `/gazebo_bridge/<world>/pose_info`
  (`tf2_msgs/msg/TFMessage`, признак живости моста).

Узел `iiwa_simulation` запускается после подтверждения готовности Gazebo и
ожидает готовности MoveIt Planning Scene. Для подтверждения изменений
используются реальный поток поз Gazebo (с именами и entity ID через
`gz-transport`) и чтение Planning Scene через `/get_planning_scene`.

## Топики

| Топик | Тип | Назначение |
|---|---|---|
| `/simulation/state` | `iiwa_msgs/msg/SimulationStatus` | Статус: режим, согласованность, `revision`, `epoch`, пауза, скорость, код и русская причина. |
| `/scene/snapshot` | `iiwa_msgs/msg/SceneSnapshot` | Полный снимок управляемых объектов сцены. |
| `/simulation/objects` | `iiwa_msgs/msg/SceneSnapshot` | Тот же снимок объектов для группы `simulation`. |

## Сервисы

| Сервис | Тип | Назначение |
|---|---|---|
| `/simulation/status` | `iiwa_msgs/srv/GetSimulationStatus` | Чтение статуса (доступно и в физическом режиме). |
| `/simulation/control` | `iiwa_msgs/srv/ControlSimulation` | Операции `status`, `pause`, `resume`, `step`, `reset`, `set_speed_factor`. |
| `/scene/create_object` | `iiwa_msgs/srv/CreateSceneObject` | Создание SDF-объекта (`box`, `cylinder`, `sphere`) и diff в Planning Scene. |
| `/scene/update_object` | `iiwa_msgs/srv/UpdateSceneObject` | Перемещение/изменение геометрии объекта с подтверждением. |
| `/scene/delete_object` | `iiwa_msgs/srv/DeleteSceneObject` | Удаление объекта из Gazebo и Planning Scene. |
| `/scene/attach_object` | `iiwa_msgs/srv/AttachObject` | Захват объекта: `AttachedCollisionObject` без world-дубля. |
| `/scene/detach_object` | `iiwa_msgs/srv/DetachObject` | Освобождение объекта в мире без attached-дубля. |
| `/scene/check_collision`, `/scene/check_path` | `iiwa_msgs/srv/CheckCollision` | Проверка пути TCP по сцене с проверкой `expected_revision`/`expected_epoch`. |
| `/scene/validate_plan` | `iiwa_msgs/srv/ValidatePlan` | Проверка актуальности плана по `revision` и `epoch`. |
| `/scene/get_scene` | `iiwa_msgs/srv/GetScene` | Полный снимок сцены. |

## Координаты и геометрия

Позы объектов в запросах и сообщениях задаются в кадре планирования
`world` (совпадает с `base_link` URDF). При передаче в Gazebo узел учитывает
позу базы робота из настроек запуска (`robot_base_x/y/z` и углы). Статические
объекты мира (стол `collaborative_robot_table` и верхняя D455) читаются из SDF
мира и один раз добавляются в Planning Scene; собственные звенья робота в
Planning Scene не дублируются.

Размеры объектов: `box` — `x, y, z`; `cylinder` — диаметр `x=y`, высота `z`;
`sphere` — диаметр по всем осям.

## Согласованность, ревизии и эпохи

- `revision` увеличивается после каждого подтверждённого изменения Gazebo и
  Planning Scene, а также после полного согласования сцены.
- `epoch` меняется при каждом сбросе мира, даже если `/clock` вернулся назад
  или совпал. После сброса старые токены (`revision`, `epoch`) недействительны.
- При потере моста или сбросе статус показывает `consistent=false`,
  `stale=true` и код причины (`BRIDGE_LOST`, `WORLD_RESET`) до получения
  полного снимка сцены. После восстановления сцена снова согласована с новым
  `revision`; прежние задачи и планы не возобновляются.
- Пауза Gazebo не является программным остановом движения: узел не управляет
  Motion Manager и не посылает команды исполнителю.

## Основные коды ошибок

`OK`, `SYNCING`, `SIMULATION_DISABLED`, `SCENE_INCONSISTENT`, `BRIDGE_LOST`,
`WORLD_RESET`, `OBJECT_NOT_FOUND`, `OBJECT_ALREADY_EXISTS`, `OBJECT_ATTACHED`,
`NOT_PAUSED`, `INVALID_SPEED_FACTOR`, `INVALID_OBJECT_ID`, `INVALID_SHAPE`,
`INVALID_DIMENSIONS`, `INVALID_POSE`, `INVALID_PATH`, `INVALID_RADIUS`,
`PATH_COLLISION`, `STALE_SCENE_REVISION`, `STALE_SCENE_EPOCH`.
