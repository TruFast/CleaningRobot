# CleaningRobot

## Вспомогательные команды:
### запуск симуляции
ros2 launch cleaning_robot_py spawn_robot.launch.py

### сборка билда
colcon build --packages-select cleaning_robot_py --symlink-install

### Запуск движения
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.3}, angular: {z: 0.0}}" -r 10
### Остановить движение
ros2 topic pub /cmd_vel geometry_msgs/msg/Twist "{linear: {x: 0.0}, angular: {z: 0.0}}" --once