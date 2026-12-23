# Результат планирования для одного выбранного планировщика
# Идентификатор планировщика из реестра
string planner
# Конвейер планирования
string pipeline
# Идентификатор алгоритма
string planner_id
# План построен успешно
bool success
# Стабильный машинный код
string code
# Русская причина или сообщение
string message
# Планировщик завершён по таймауту
bool timed_out
# Время планирования [с]
float64 planning_time
# Доля прохождения Cartesian Path; 1.0 для остальных целей
float64 cartesian_fraction
# Ревизия сцены, на которой построен план
uint32 revision
# Эпоха мира, на которой построен план
uint64 epoch
# Построенная траектория; пуста при ошибке
moveit_msgs/RobotTrajectory trajectory
