# CleaningRobot

## Вспомогательные команды:
### запуск симуляции
source install/setup.bash
ros2 launch cleaning_robot_py spawn_robot.launch.py

### сборка билда
source /opt/ros/jazzy/setup.bash
colcon build --packages-select cleaning_robot_py --symlink-install

### Запуск движения
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}" -r 10
### Остановить движение
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" --once

### Запустить ноду уборки
ros2 run cleaning_robot_py cleaning_controller

### mapping node
source /opt/ros/jazzy/setup.bash
source ~/CleaningRobot/cleaning_robot_ws/install/setup.bash
python3 ~/CleaningRobot/cleaning_robot_ws/src/cleaning_robot_py/cleaning_robot_py/mapping_node.py

### Map
rviz2

### coverage node
source /opt/ros/jazzy/setup.bash
source ~/CleaningRobot/cleaning_robot_ws/install/setup.bash
python3 ~/CleaningRobot/cleaning_robot_ws/src/cleaning_robot_py/cleaning_robot_py/coverage_node.py

- Рабочая ROS 2-область находится в ~/CleaningRobot/cleaning_robot_ws.
- Пакет робота: cleaning_robot_py.
- Модель робота: models/cleaning_robot/model.sdf.
- Модель комнаты уже создана: models/cleaning_room/model.sdf.
- Существующий мир Gazebo: worlds/empty_test.sdf.
- Файл запуска: launch/spawn_robot.launch.py.