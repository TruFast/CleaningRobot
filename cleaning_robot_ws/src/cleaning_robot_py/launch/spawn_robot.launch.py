from launch import LaunchDescription
from launch.actions import ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory
import os

def generate_launch_description():
    pkg_share = get_package_share_directory('cleaning_robot_py')
    world_file = os.path.join(pkg_share, 'worlds', 'empty_test.sdf')
    model_path = os.path.join(pkg_share, 'models')

    # Чтобы Gazebo видел модель
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=model_path + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    )

    # Запуск Gazebo
    gz_sim = ExecuteProcess(
        cmd=['gz', 'sim', '-r', world_file],
        output='screen'
    )

    # Спавн робота (с небольшой задержкой)
    spawn_robot = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-world', 'empty_test',
                    '-file', os.path.join(pkg_share, 'models', 'cleaning_robot', 'model.sdf'),
                    '-name', 'cleaning_robot',
                    '-x', '0',
                    '-y', '0',
                    '-z', '0.2'
                ],
                output='screen'
            )
        ]
    )

    # Мост ROS 2 ↔ Gazebo
    bridge = Node(
        package='ros_gz_bridge',
        executable='parameter_bridge',
        arguments=[
            # Управление роботом
            '/cmd_vel@geometry_msgs/msg/Twist]gz.msgs.Twist',
            # Одометрия
            '/odom@nav_msgs/msg/Odometry[gz.msgs.Odometry',
            # TF
            '/model/cleaning_robot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # Часы симуляции
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Бампер (контактный датчик)
            '/world/empty_test/model/cleaning_robot/link/bumper_link/sensor/bumper_sensor/contact@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts',
            # Лидар
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        remappings=[
            ('/model/cleaning_robot/tf', '/tf'),
        ],
        output='screen'
    )

    return LaunchDescription([
        set_gz_resource_path,
        gz_sim,
        spawn_robot,
        bridge,
    ])