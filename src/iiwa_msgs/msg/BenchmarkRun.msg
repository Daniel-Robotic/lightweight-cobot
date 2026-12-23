# Запись одного запуска серии сравнения планировщиков
# Идентификатор серии
string series_id
# Порядковый номер запуска в серии
uint32 index
# Идентификатор планировщика pipeline/planner_id
string planner
# Конвейер планирования
string pipeline
# Идентификатор алгоритма внутри конвейера
string planner_id
# Номер повтора (с 1)
uint32 repeat
# Имя использованного зерна (seed)
string seed
# Исход запуска: SUCCESS | FAILED | TIMEOUT | CANCELLED
string outcome
# Стабильный машинный код
string code
# Русская причина отказа или сообщение
string message
# Планирование успешно
bool success
# Запуск завершён по таймауту
bool timed_out
# Запуск отменён
bool cancelled
# Таймаут запуска [с]
float64 timeout_s
# Метрики запуска
iiwa_msgs/BenchmarkMetrics metrics
# Есть нормализованная траектория
bool has_trajectory
# Нормализованная траектория с общим шагом дискретизации
moveit_msgs/RobotTrajectory trajectory

# Ревизия сцены, на которой выполнен запуск
uint32 revision
# Эпоха мира, на которой выполнен запуск
uint64 epoch
