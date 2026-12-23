# Неизменяемая версия траектории в хранилище Motion Manager
# Уникальный идентификатор версии
string id
# Время создания версии
builtin_interfaces/Time created_at
# Время последнего изменения метаданных версии
builtin_interfaces/Time modified_at
# Канонический порядок суставов joint1…joint7
string[] joint_order
# Единицы измерения положения [рад]
string position_unit
# Единицы измерения скорости [рад/с]
string velocity_unit
# Единицы измерения ускорения [рад/с^2]
string acceleration_unit
# Единицы измерения времени [с]
string time_unit
# Отпечаток робота: инструмент, кинематика и конфигурация
string robot_fingerprint
# Имя активного инструмента на момент проверки
string tool_name
# Стартовое состояние суставов, для которого сохранена траектория [рад]
float64[7] start_joints
# Ревизия сцены на момент проверки версии
uint32 revision
# Эпоха мира на момент проверки версии
uint64 epoch
# Версия прошла проверку структуры, лимитов и коллизий
bool valid
# Выдано разрешение на исполнение именно для этой версии
bool execution_authorized
# Стабильный машинный код последней проверки
string code
# Русская причина или сообщение последней проверки
string message
# Точки траектории с точными временами и положениями
iiwa_msgs/TrajectoryWaypoint[] waypoints
# Траектория в формате Motion Manager
moveit_msgs/RobotTrajectory trajectory
# Снимок сцены, на которой выполнена проверка версии
moveit_msgs/PlanningScene scene_snapshot
# Формат источника версии: csv | json | retime | smooth
string source_format
# В исходных данных были заданы скорости
bool has_velocities
# В исходных данных были заданы ускорения
bool has_accelerations
