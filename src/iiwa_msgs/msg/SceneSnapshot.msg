# Полный снимок управляемых объектов сцены
std_msgs/Header header
# Номер ревизии согласованной сцены
uint32 revision
# Номер эпохи мира
uint64 epoch
# Сцена согласована
bool consistent
# Сцена устарела
bool stale
# Машинный код состояния
string code
# Русское описание состояния
string message
# Объекты сцены под управлением узла
SceneObject[] objects
# Встроенные статические примитивы мира (не управляются как объекты сцены)
SceneObject[] static_objects
