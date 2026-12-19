# Единая команда Servo через Motion Manager
std_msgs/Header header
# Тип команды: joints | twist | pose
string type
# Идентификатор потока команд Servo
string stream_id
# Порядковый номер команды в потоке
uint64 sequence
# Срок действия команды [с]; 0 — значение по умолчанию
float64 ttl
# Команда движения суставов для type=joints
control_msgs/JointJog joint_jog
# Скорость TCP для type=twist
geometry_msgs/TwistStamped twist
# Целевая поза для type=pose
geometry_msgs/PoseStamped pose
