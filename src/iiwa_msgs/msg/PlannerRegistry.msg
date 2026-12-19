# Реестр планировщиков, построенный по установленным плагинам и профилям
std_msgs/Header header
# Группа планирования
string group_name
# Версия MoveIt
string moveit_version
# Версия OMPL
string ompl_version
# Машиночитаемое представление реестра в JSON
string json
# Записи планировщиков, включая несовместимые
PlannerInfo[] planners
