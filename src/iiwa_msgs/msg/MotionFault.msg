# Сигнал неисправности контура движения
std_msgs/Header header
# Идентификатор трассы движения
string trace_id
# Идентификатор задачи
string task_id
# Идентификатор плана
string plan_id
# Ветка контролируемого останова: stop | stop_and_lock
string branch
# Стабильный машинный код неисправности
string code
# Русская причина неисправности
string message
# Источник неисправности: feedback | timeout | profile | tracking | driver | safety
string source
# Имя отказавшего сустава, если применимо
string joint_name
# Запрошен независимый защитный останов
bool safety_stop_requested
# Независимый защитный останов подтверждён командой приводу
bool safety_stop_confirmed
# Код независимого защитного останова
string safety_code
# Сообщение независимого защитного останова
string safety_message
# Прошедшее время останова [с]
float64 elapsed
