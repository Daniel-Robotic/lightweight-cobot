# Обратная связь контролируемого останова движения
std_msgs/Header header
# Состояние диспетчера на момент публикации
string state
# Идентификатор задачи
string task_id
# Идентификатор плана
string plan_id
# Ветвь останова: stop | stop_and_lock
string branch
# Фаза останова: braking | settling | stopped | fault
string phase
string[] joint_names
float64[] positions
float64[] velocities
# Максимальная по модулю скорость суставов [рад/с]
float64 max_velocity
# Прошедшее время останова [с]
float64 elapsed
# Останов подтверждён обратной связью
bool confirmed
# Стабильный машинный код
string code
# Русская причина или сообщение
string message

# Уникальный идентификатор запроса останова
string request_id
# Запрос останова принят диспетчером (отличается от подтверждения результата)
bool request_accepted
# Ветка останова усилена до блокировки повтором или stop-and-lock
bool latched
# Стабильный машинный код неисправности при phase=fault
string fault_code
# Запрошен независимый защитный останов
bool safety_stop_requested
# Независимый защитный останов подтверждён командой приводу
bool safety_stop_confirmed
# Идентификатор трассы движения
string trace_id
