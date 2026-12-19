# Именованная позиция из штатного SRDF или пользовательского хранилища
# Уникальное имя позиции
string name
# Позиция задана в штатном SRDF и не может быть изменена или удалена
bool builtin
# Группа планирования
string group
# Семь положений суставов в каноническом порядке joint1…joint7 [рад]
float64[7] positions
# Канонический порядок суставов joint1…joint7
string[] joint_order
# Описание назначения позиции
string description
# Время создания пользовательской позиции
builtin_interfaces/Time created_at
# Время последнего изменения пользовательской позиции
builtin_interfaces/Time modified_at
