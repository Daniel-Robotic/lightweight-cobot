# Универсальный запрос движения через Motion Manager
# Режим: plan_only | plan_and_execute | execute
string mode
# Идентификатор сохранённого плана для режима execute
string plan_id
# Явно выбранный конвейер планирования MoveIt
string pipeline
# Явно выбранный планировщик MoveIt
string planner_id
# Цель движения для планирующих режимов или plan_only
iiwa_msgs/MotionGoal goal
# Масштаб скорости 0.0–1.0; 0 — значение профиля
float32 speed
# Масштаб ускорения 0.0–1.0; 0 — значение профиля
float32 accel_scale
# Время планирования [с]; 0 — значение профиля
float64 planning_time
# Источник запроса (web | ros | sequence | ...)
string source
# Ожидаемая ревизия сцены; 0 — не проверять
uint32 expected_revision
# Ожидаемая эпоха мира; 0 — не проверять
uint64 expected_epoch
# Использовать переданный снимок стартового состояния
bool has_start_state
# Снимок стартового состояния
moveit_msgs/RobotState start_state
# Применить сглаживание Ruckig
bool smooth_ruckig
# Таймаут планирования [с]; 0 — значение профиля
float64 timeout
# Ожидаемый отпечаток инструмента; пусто — не проверять дополнительно
string expected_tool_fingerprint
