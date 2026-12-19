# Единая цель движения через Motion Manager
# Тип цели: joints | pose | relative | named | sequence | cartesian_path | trajectory
string type
# Целевые положения суставов для type=joints
float64[7] joints
# Целевая поза для type=pose
geometry_msgs/PoseStamped pose
# Относительное смещение TCP для type=relative в кадре pose
geometry_msgs/PoseStamped relative_pose
# Имя именованной цели для type=named
string named_target
# Сегменты Motion Sequence для type=sequence
iiwa_msgs/PilzSegment[] segments
# Точки Cartesian Path для type=cartesian_path
geometry_msgs/PoseStamped[] cartesian_poses
# Готовая траектория для type=trajectory
moveit_msgs/RobotTrajectory trajectory

# Признак задания центра окружности для цели pose (CIRC)
bool has_center
# Центр окружности для цели pose (CIRC)
geometry_msgs/PoseStamped center
# Признак задания промежуточной точки дуги для цели pose (CIRC)
bool has_intermediate
# Промежуточная точка дуги для цели pose (CIRC)
geometry_msgs/PoseStamped intermediate
