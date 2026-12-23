# Сохранённый план движения с идентификатором и снимком контекста
string plan_id
# Задача, создавшая план
string task_id
# Режим, в котором создан план
string mode
# Источник запроса
string source
# Время сохранения плана
builtin_interfaces/Time created_at
# Стартовое состояние суставов, для которого построен план
float64[7] start_joints
# Ревизия сцены на момент планирования
uint32 revision
# Эпоха мира на момент планирования
uint64 epoch
# Отпечаток инструмента и его конфигурации
string tool_fingerprint
# Имя активного инструмента
string tool_name
# План пригоден к исполнению
bool valid
# Стабильный машинный код
string code
# Русская причина или сообщение
string message
# Траектория плана
moveit_msgs/RobotTrajectory trajectory
# Снимок планирующей сцены на момент построения плана
moveit_msgs/PlanningScene scene_snapshot
