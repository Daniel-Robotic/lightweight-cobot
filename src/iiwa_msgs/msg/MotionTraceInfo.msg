# Описание записанной трассы движения
# Идентификатор трассы
string trace_id
# Вид трассы: execution | servo | stop | fault
string kind
# Идентификатор задачи
string task_id
# Идентификатор плана
string plan_id
# Ветка останова: stop | stop_and_lock
string branch
# Источник движения или запроса
string source
# Путь к файлу трассы в формате JSON Lines
string file_path
# Формат файла: iiwa-motion-trace-v1
string format
# Число записанных измерений
uint64 sample_count
# Число командных точек
uint64 command_count
# Время начала в симуляционном времени [с]
float64 started_sim_time
# Время окончания в симуляционном времени [с]
float64 completed_sim_time
# Длительность записи [с]
float64 duration
# Трасса завершена
bool complete
# Итоговое состояние
string state
# Итоговый машинный код
string code
# Итоговое сообщение
string message
# Код неисправности, если была
string fault_code
