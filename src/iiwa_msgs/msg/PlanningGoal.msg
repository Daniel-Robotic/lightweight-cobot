# Цель планирования движения
# Тип цели: joints | pose | named | cartesian_path | sequence
string type
# Целевые положения суставов для type=joints
float64[7] joints
# Целевая поза для type=pose
geometry_msgs/PoseStamped pose
# Имя именованной цели для type=named
string named_target
# Точки декартова пути для type=cartesian_path
geometry_msgs/PoseStamped[] cartesian_poses
# Максимальный шаг интерполяции Cartesian Path [м]
float64 cartesian_max_step
# Минимально допустимая доля прохождения Cartesian Path; 0 — значение профиля
float64 min_cartesian_fraction
# Сегменты Motion Sequence для type=sequence
iiwa_msgs/PilzSegment[] segments
# Признак задания центра окружности для одиночного CIRC
bool has_center
# Центр окружности для одиночного CIRC
geometry_msgs/PoseStamped center
# Признак задания промежуточной точки для одиночного CIRC
bool has_intermediate
# Промежуточная точка для одиночного CIRC
geometry_msgs/PoseStamped intermediate
# Масштаб скорости; 0 — значение профиля
float64 velocity_scaling
# Масштаб ускорения; 0 — значение профиля
float64 acceleration_scaling
# Число попыток планирования; 0 — значение профиля
int32 planning_attempts
# Разрешённое время планирования [с]; 0 — значение профиля
float64 planning_time
# Учитывать коллизии при планировании
bool avoid_collisions
# Использовать ограничения пути
bool use_path_constraints
# Ограничения пути
moveit_msgs/Constraints path_constraints
