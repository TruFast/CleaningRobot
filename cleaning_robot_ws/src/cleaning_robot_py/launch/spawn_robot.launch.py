import math
import os
from pathlib import Path
import tempfile
import xml.etree.ElementTree as ET

from launch import LaunchDescription
from launch.actions import OpaqueFunction, RegisterEventHandler
from launch.conditions import IfCondition
from launch.event_handlers import OnShutdown
from launch.substitutions import LaunchConfiguration
from launch.actions import DeclareLaunchArgument, ExecuteProcess, SetEnvironmentVariable, TimerAction
from launch_ros.actions import Node
from ament_index_python.packages import get_package_share_directory


def simulator(context, worlds_dir):
    world_name = LaunchConfiguration('world').perform(context)
    world_file = Path(worlds_dir) / f'{world_name}.sdf'
    speed = float(LaunchConfiguration('speed').perform(context))
    if not math.isfinite(speed) or speed <= 0:
        raise ValueError('speed должен быть конечным положительным числом')
    world = ET.parse(world_file)
    world.find('./world/physics/real_time_factor').text = str(speed)
    with tempfile.NamedTemporaryFile(suffix='.sdf', delete=False) as tmp:
        world.write(tmp, encoding='utf-8', xml_declaration=True)

    def cleanup(context):
        Path(tmp.name).unlink(missing_ok=True)

    cmd = ['gz', 'sim', '-r']
    if IfCondition(LaunchConfiguration('headless')).evaluate(context):
        cmd.extend(['-s', '--headless-rendering'])
    return [
        RegisterEventHandler(OnShutdown(on_shutdown=[OpaqueFunction(function=cleanup)])),
        ExecuteProcess(cmd=cmd + [tmp.name], output='screen'),
    ]


def generate_launch_description():
    pkg_share = get_package_share_directory('cleaning_robot_py')
    worlds_dir = Path(pkg_share) / 'worlds'
    world = LaunchConfiguration('world')
    bumper_topic = ['/world/', world, '/model/cleaning_robot/link/bumper_link/'
                    'sensor/bumper_sensor/contact']
    model_path = os.path.join(pkg_share, 'models')

    # Чтобы Gazebo видел модель
    set_gz_resource_path = SetEnvironmentVariable(
        name='GZ_SIM_RESOURCE_PATH',
        value=model_path + ':' + os.environ.get('GZ_SIM_RESOURCE_PATH', '')
    )

    gz_sim = OpaqueFunction(function=simulator, args=[worlds_dir])

    # Спавн робота (с небольшой задержкой)
    spawn_robot = TimerAction(
        period=2.0,
        actions=[
            Node(
                package='ros_gz_sim',
                executable='create',
                arguments=[
                    '-world', world,
                    '-file', os.path.join(pkg_share, 'models', 'cleaning_robot', 'model.sdf'),
                    '-name', 'cleaning_robot',
                    '-x', LaunchConfiguration('x'),
                    '-y', LaunchConfiguration('y'),
                    '-Y', LaunchConfiguration('yaw'),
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
            "/ground_truth@nav_msgs/msg/Odometry[gz.msgs.Odometry",
            # TF
            '/model/cleaning_robot/tf@tf2_msgs/msg/TFMessage[gz.msgs.Pose_V',
            # Часы симуляции
            '/clock@rosgraph_msgs/msg/Clock[gz.msgs.Clock',
            # Бампер (контактный датчик)
            [*bumper_topic, '@ros_gz_interfaces/msg/Contacts[gz.msgs.Contacts'],
            # Лидар
            '/scan@sensor_msgs/msg/LaserScan[gz.msgs.LaserScan',
        ],
        remappings=[
            ('/model/cleaning_robot/tf', '/tf'),
            (bumper_topic, '/bumper'),
        ],
        output='screen'
    )

    return LaunchDescription([
        DeclareLaunchArgument('world', default_value='empty_test',
                              choices=['empty_test', 'room2', 'room3']),
        DeclareLaunchArgument('speed', default_value='1.0', description='Target real-time factor'),
        DeclareLaunchArgument('headless', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('rviz', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('clean', default_value='false', choices=['true', 'false']),
        DeclareLaunchArgument('x', default_value='0'),
        DeclareLaunchArgument('y', default_value='0'),
        DeclareLaunchArgument('yaw', default_value='0'),
        set_gz_resource_path,
        gz_sim,
        spawn_robot,
        bridge,
        Node(
            package='rviz2',
            executable='rviz2',
            arguments=['-d', os.path.join(pkg_share, 'config', 'cleaning.rviz')],
            condition=IfCondition(LaunchConfiguration('rviz')),
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
        Node(
            package='cleaning_robot_py',
            executable='cleaning_controller',
            condition=IfCondition(LaunchConfiguration('clean')),
            parameters=[{'use_sim_time': True}],
            output='screen',
        ),
    ])
