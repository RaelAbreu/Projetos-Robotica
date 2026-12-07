import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, OpaqueFunction, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node
from nav2_common.launch import RewrittenYaml


def _setup(context):
    pkg = get_package_share_directory('robot_control')
    nav2_dir = get_package_share_directory('nav2_bringup')
    arg = lambda name: LaunchConfiguration(name).perform(context)

    map_yaml = arg('map') or os.path.join(pkg, 'maps', 'warehouse_map.yaml')
    base_params_file = arg('params_file') or os.path.join(pkg, 'config', 'nav2_params.yaml')
    bt_xml = os.path.join(pkg, 'behavior_trees', 'navigate_warehouse.xml')

    configured_params = RewrittenYaml(
        source_file=base_params_file,
        param_rewrites={'default_nav_to_pose_bt_xml': bt_xml},
        convert_types=True,
    )

    robot_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'arena_bringup.launch.py')),
        launch_arguments={
            'robot_name': arg('robot_name'),
            'x': arg('x'),
            'y': arg('y'),
            'z': arg('z'),
            'yaw': arg('yaw'),
            'odom_source': 'wheels',
            'slam_mapping': 'false',
            'publish_static_map_odom': 'false',
            'rviz': 'false',
        }.items(),
    )

    nav2_bringup = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(nav2_dir, 'launch', 'bringup_launch.py')),
        launch_arguments={
            'slam': 'False',
            'map': map_yaml,
            'use_sim_time': 'True',
            'params_file': configured_params,
            'autostart': 'True',
            'use_composition': 'True',
        }.items(),
    )

    rviz_cfg = arg('rviz_config') or os.path.join(nav2_dir, 'rviz', 'nav2_default_view.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', rviz_cfg],
        parameters=[{'use_sim_time': True}],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )

    return [
        robot_bringup,
        TimerAction(period=8.0, actions=[nav2_bringup]),
        TimerAction(period=10.0, actions=[rviz]),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='my_robot'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.18'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('map', default_value=''),
        DeclareLaunchArgument('params_file', default_value=''),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('rviz_config', default_value=''),
        OpaqueFunction(function=_setup),
    ])
