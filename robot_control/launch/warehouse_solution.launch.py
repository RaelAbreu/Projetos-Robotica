import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    pkg = get_package_share_directory('robot_control')
    arg = lambda name: LaunchConfiguration(name).perform(context)
    auto_start = arg('auto_start').lower() in ('true', '1', 'yes', 'sim')
    enable_groot = arg('groot').lower() in ('true', '1', 'yes', 'sim')

    nav2_stack = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'warehouse_nav2.launch.py')),
        launch_arguments={
            'robot_name': arg('robot_name'),
            'x': arg('x'),
            'y': arg('y'),
            'z': arg('z'),
            'yaw': arg('yaw'),
            'rviz': arg('rviz'),
        }.items(),
    )

    skills_server = Node(
        package='robot_control',
        executable='warehouse_planner',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'auto_start': auto_start,
            'arrival_tolerance': float(arg('arrival_tolerance')),
            'robot_name': arg('robot_name'),
            'home_x': float(arg('x')),
            'home_y': float(arg('y')),
            'home_yaw': float(arg('yaw')),
        }],
    )

    bt_xml = os.path.join(pkg, 'behavior_trees', 'task_planner.xml')
    bt_executor = Node(
        package='warehouse_task_bt',
        executable='bt_executor',
        output='screen',
        parameters=[{
            'use_sim_time': True,
            'bt_xml': bt_xml,
            'groot': enable_groot,
            'tick_hz': 5.0,
        }],
    )

    return [
        nav2_stack,
        TimerAction(period=12.0, actions=[skills_server, bt_executor]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='my_robot'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.18'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('auto_start', default_value='true',
                              description='Chama /challenge04/start automaticamente assim que Nav2 estiver pronto'),
        DeclareLaunchArgument('groot', default_value='true',
                              description='Ativa publicador ZMQ (portas 1666/1667) para monitorar a BT da tarefa no Groot'),
        DeclareLaunchArgument('arrival_tolerance', default_value='0.65'),
        DeclareLaunchArgument('rviz', default_value='false'),
        OpaqueFunction(function=_setup),
    ])
