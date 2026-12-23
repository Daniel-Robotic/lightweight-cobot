# Состояние симуляции и согласованности сцены
std_msgs/Header header
# Режим оборудования: simulation | real
string mode
# Признак симуляционного режима
bool in_simulation
# Сцена согласована между Gazebo и Planning Scene
bool consistent
# Сцена устарела и требует полного снимка
bool stale
# Состояние моста: connected | lost | recovering | not_applicable
string bridge_state
# Номер ревизии согласованной сцены
uint32 revision
# Номер эпохи мира; меняется при сбросе
uint64 epoch
# Признак паузы симуляции
bool paused
# Признак одиночного шага
bool stepping
# Положительный коэффициент скорости симуляции
float64 speed_factor
# Симуляционное время /clock в секундах
float64 sim_time
# Имя мира Gazebo
string world_name
# Кадр планирования
string planning_frame
# Последний машинный код состояния или ошибки
string code
# Русское описание состояния или ошибки
string message
# Количество объектов сцены под управлением узла
uint32 object_count
