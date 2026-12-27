# Результат геометрии для одной точки: поза TCP в запрошенном фрейме,
# положение центра joint4, преобразования подвижных звеньев,
# якобиан 6×7 (42 значения построчно), сингулярности и минимальный зазор [м].
geometry_msgs/Pose tcp_pose
geometry_msgs/Point elbow_position
string[] link_names
float64[] link_transforms
float64[42] jacobian
float64[] singular_values
uint32 rank
float64 condition_number
float64 manipulability
float64 min_distance
bool collision
bool self_collision
