# Серия сравнения планировщиков: снимок задачи, сырые прогоны и сводка
# Идентификатор серии
string series_id
# Время создания снимка
builtin_interfaces/Time created_at
# Группа планирования
string group_name
# Ссылка TCP для декартовых целей
string pose_link
# Зафиксированная сцена
moveit_msgs/PlanningScene scene
# Зафиксированное стартовое состояние
moveit_msgs/RobotState start_state
# Стартовые положения семи суставов [рад]
float64[7] start_joints
# Единая цель всех запусков серии
iiwa_msgs/PlanningGoal goal
# Версия MoveIt
string moveit_version
# Версия OMPL
string ompl_version
# Явно выбранные планировщики из реестра
iiwa_msgs/PlannerInfo[] selected_planners
# Число повторов каждого планировщика
int32 repeats
# Имена доступных зёрен (seed) планирования
string[] seed_names
# Плоский список положений зёрен: по семь суставов [рад] на зерно
float64[] seed_joints_flat
# Бюджет времени планирования MoveIt на запуск [с]
float64 planning_time_budget_s
# Таймаут одного запуска [с]
float64 timeout_s
# Масштаб скорости
float64 velocity_scaling
# Масштаб ускорения
float64 acceleration_scaling
# Число попыток планирования
int32 planning_attempts
# Флаг сглаживания Ruckig (для сравнения выключен)
bool smooth_ruckig
# Шаг дискретизации траектории [с]
float64 discretization_step_s
# Способ временной параметризации
string parametrization
# Способ оценки рывка
string jerk_method
# Способ оценки минимального зазора
string clearance_method
# Ревизия сцены
uint32 revision
# Эпоха мира
uint64 epoch
# Отдельные записи запусков
iiwa_msgs/BenchmarkRun[] runs
# Всего запусков
uint32 total_runs
# Успешных запусков
uint32 success_count
# Неуспешных запусков
uint32 failure_count
# Запусков с таймаутом
uint32 timeout_count
# Отменённых запусков
uint32 cancelled_count
# Доля успешных запусков
float64 success_rate
# Флаги доступности сводных метрик в порядке полей BenchmarkMetrics
bool[7] summary_metric_available
# Число значений сводных метрик в порядке полей BenchmarkMetrics
uint32[7] summary_metric_count
# Средние значения сводных метрик; NaN при отсутствии значений
float64[7] summary_metric_mean
# Минимальные значения сводных метрик; NaN при отсутствии значений
float64[7] summary_metric_min
# Максимальные значения сводных метрик; NaN при отсутствии значений
float64[7] summary_metric_max
# Полная сводка в JSON, включая статистику по планировщикам
string summary_json
