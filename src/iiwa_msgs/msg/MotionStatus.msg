# Состояние диспетчера движения (Motion Manager)
std_msgs/Header header
# Состояние: IDLE | PLANNING | READY | EXECUTING | SERVO | STOPPING | LOCKED | FAULT
string state
# Идентификатор текущей или последней задачи
string task_id
# Идентификатор активного или последнего плана
string plan_id
# Идентификатор владельца движения (задача или servo)
string owner
# Источник владельца движения (web | ros | sequence | move_group | servo | ...)
string source
# Режим последней задачи: plan_only | plan_and_execute | execute | servo
string mode
# Стабильный машинный код
string code
# Русская причина или сообщение
string message
# Движение заблокировано
bool locked
# Servo активно
bool servo_active
# Идентификатор активного потока команд Servo
string servo_stream_id
# Порядковый номер последней принятой команды Servo
uint64 servo_sequence
# Отпечаток активного инструмента и его конфигурации
string tool_fingerprint
# Ревизия сцены
uint32 revision
# Эпоха мира
uint32 epoch
# Счётчик реально принятых приводом команд движения во внутреннем контуре
uint64 drive_command_count
# Число задач в таблице
uint32 task_count
# Число сохранённых планов
uint32 plan_count
# Фаза контролируемого останова: пусто | braking | settling | stopped | fault
string stop_phase
# Признак подтверждённого останова
bool stop_confirmed

# Ветка контролируемого останова: stop | stop_and_lock
string stop_branch
# Идентификатор последнего запроса останова
string stop_request_id
# Запрос останова принят диспетчером (отличается от подтверждения результата)
bool stop_request_accepted
# Стабильный машинный код неисправности
string fault_code
# Русская причина неисправности
string fault_message
# Признак активной неисправности
bool fault_active
# Запрошен независимый защитный останов
bool safety_stop_requested
# Независимый защитный останов подтверждён командой приводу
bool safety_stop_confirmed
# Эпоха движения: меняется при stop, cancel и reset
uint64 motion_epoch
# Идентификатор последней записанной трассы
string trace_id

# Имя активного инструмента
string tool_name
