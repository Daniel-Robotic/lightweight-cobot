# Описание планировщика из реестра MoveIt
# Уникальный идентификатор вида pipeline/planner_id
string id
# Имя конвейера планирования MoveIt
string pipeline
# Идентификатор алгоритма внутри конвейера
string planner_id
# Класс плагина MoveIt
string plugin
# Версия пакета плагина
string version
# Тип алгоритма OMPL (geometric::RRTConnect и т.п.)
string algorithm_type
# Планировщик доступен для группы iiwa_arm
bool available
# Русская причина недоступности
string reason
# Поддерживаемые цели: joints | pose | named | cartesian_path | sequence
string[] supported_goals
# Поддерживаемые ограничения и возможности
string[] supported_constraints
# Поддержка Motion Sequence
bool supports_sequence
# Поддержка blending переходов
bool supports_blending
