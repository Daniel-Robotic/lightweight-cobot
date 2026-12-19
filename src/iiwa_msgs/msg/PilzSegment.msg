# Сегмент промышленной последовательности Pilz
# Тип движения: ptp | lin | circ
string motion
# Тип цели: joints | pose
string goal_type
# Целевые положения суставов для goal_type=joints
float64[7] joints
# Целевая поза для goal_type=pose
geometry_msgs/PoseStamped pose
# Признак задания центра окружности для CIRC
bool has_center
# Центр окружности для CIRC
geometry_msgs/PoseStamped center
# Признак задания промежуточной точки дуги для CIRC
bool has_intermediate
# Промежуточная точка дуги для CIRC
geometry_msgs/PoseStamped intermediate
# Радиус сглаживания перехода к следующему сегменту [м]
float64 blend_radius
# Масштаб скорости сегмента; 0 — использовать общий масштаб запроса
float64 velocity_scaling
# Масштаб ускорения сегмента; 0 — использовать общий масштаб запроса
float64 acceleration_scaling
