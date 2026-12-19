# Запись задачи в таблице диспетчера движения
string task_id
# Источник запроса
string source
# Режим исполнения: plan_only | plan_and_execute | execute | servo
string mode
# Тип цели или движения
string target_type
# Состояние задачи
string state
# Связанный план
string plan_id
# Стабильный машинный код
string code
# Русская причина или сообщение
string message
# Время создания задачи
builtin_interfaces/Time created_at
# Время последнего изменения задачи
builtin_interfaces/Time updated_at

# Запрошена отмена задачи; canceled выдаётся только после подтверждения останова
bool cancel_requested
# Связанная версия траектории в хранилище Motion Manager
string trajectory_id
# Результат задачи в JSON для отдельной выдачи результата
string result_json
