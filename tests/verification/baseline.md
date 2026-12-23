# Исходное состояние проверки

- Ревизия: `7562bd48c5bf1ff8671adf129fe4f7b1a1615622`
- Рабочая копия: отдельное чистое дерево `/home/daniel/dev/ros2_iiwa7-enforce-coverage`, ветка `enforce-independent-test-coverage`; пользовательский GUI-профиль не переносился.
- ROS: Jazzy (`ROS_DISTRO=jazzy`)
- Python: 3.12.3
- Gazebo: Harmonic `8.16.0`
- MoveIt: `2.12.4-1noble.20261214.111605`
- Docker: `29.10.2`
- `openspec/changes/extend-planner-benchmark-data`: отсутствует в чистой ревизии.
- Модули экспериментов `src/iiwa_planning/iiwa_planning/experiments`: отсутствуют в чистой ревизии; зависимость E01–E07 отслеживается как внешняя.

Команды фиксации:

```bash
git rev-parse HEAD
git rev-parse --abbrev-ref HEAD
source /opt/ros/jazzy/setup.bash
python3 --version
gz sim --versions
dpkg-query -W -f='${Version}' ros-jazzy-moveit
docker --version
test -e openspec/changes/extend-planner-benchmark-data
test -e src/iiwa_planning/iiwa_planning/experiments
```
