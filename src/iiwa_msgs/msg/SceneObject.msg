# Описание объекта сцены
string id
# Имя сущности Gazebo
string gazebo_name
# Числовой идентификатор сущности Gazebo (0, если ещё не подтверждён)
uint64 gazebo_entity_id
# Форма: box | cylinder | sphere
string shape
# Поза в кадре frame_id (в снимке — в кадре world)
geometry_msgs/Pose pose
# Размеры: box (x,y,z), cylinder (диаметр, диаметр, высота), sphere (диаметр)
geometry_msgs/Vector3 dimensions
# Признак статического объекта
bool is_static
# Признак захвата объекта инструментом
bool attached
# Ссылка захвата; пусто для объекта в мире
string link_name
# Поза относительно ссылки захвата
geometry_msgs/Pose relative_pose
# Система координат позы; в снимке всегда world
string frame_id world
# Время измерения позы; ноль — последнее доступное преобразование
builtin_interfaces/Time stamp
# Учёт объекта в коллизиях MoveIt и контактах Gazebo
bool collision_enabled true
