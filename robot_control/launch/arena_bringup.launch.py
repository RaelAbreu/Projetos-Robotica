import os
import re

import xacro
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, OpaqueFunction,
                            RegisterEventHandler, TimerAction)
from launch.conditions import IfCondition
from launch.event_handlers import OnProcessExit
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context):
    pkg = get_package_share_directory('robot_control')
    sim_time = {'use_sim_time': True}
    arg = lambda name: LaunchConfiguration(name).perform(context)

    slam_mapping = arg('slam_mapping').lower() in ('true', '1', 'yes', 'sim')
    publish_map_odom = arg('publish_static_map_odom').lower() in ('true', '1', 'yes', 'sim')
    odom_source = arg('odom_source').lower()
    if odom_source not in ('wheels', 'ground_truth'):
        raise RuntimeError(f'odom_source invalido: {odom_source} (use wheels ou ground_truth)')

    controllers_file = (
        'my_robot_controllers_slam.yaml'
        if odom_source == 'ground_truth'
        else 'my_robot_controllers.yaml'
    )

    xacro_args = {
        'noise_scale': arg('noise_scale'),
        'imu_noise': arg('imu_noise'),
        'gps_noise': arg('gps_noise'),
        'lidar_noise': arg('lidar_noise'),
        'camera_noise': arg('camera_noise'),
        'lidar_fov_deg': arg('lidar_fov_deg'),
        'lidar_samples': arg('lidar_samples'),
        'controllers_file': controllers_file,
    }
    robot_description = xacro.process_file(
        os.path.join(pkg, 'urdf', 'my_robot.urdf.xacro'),
        mappings=xacro_args,
    ).toxml()
    robot_description = re.sub(r'<!--.*?-->', '', robot_description, flags=re.S)

    rsp = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        output='screen',
        parameters=[{'robot_description': robot_description, 'use_sim_time': True}],
    )

    spawn = Node(
        package='gazebo_ros',
        executable='spawn_entity.py',
        output='screen',
        arguments=[
            '-entity', arg('robot_name'),
            '-topic', 'robot_description',
            '-x', arg('x'),
            '-y', arg('y'),
            '-z', arg('z'),
            '-Y', arg('yaw'),
        ],
    )

    def spawner(name):
        return Node(
            package='controller_manager',
            executable='spawner',
            output='screen',
            arguments=[name, '--controller-manager-timeout', '60'],
        )

    jsb = spawner('joint_state_broadcaster')
    ddc = spawner('diff_drive_controller')

    nav_bridge = Node(
        package='robot_control',
        executable='nav_bridge',
        output='screen',
        parameters=[sim_time],
    )

    world_to_map = Node(
        package='tf2_ros',
        executable='static_transform_publisher',
        name='world_to_map_tf',
        arguments=[
            '--x', '0', '--y', '0', '--z', '0',
            '--roll', '0', '--pitch', '0', '--yaw', '0',
            '--frame-id', 'world', '--child-frame-id', 'map',
        ],
        parameters=[sim_time],
    )

    actions = [
        rsp,
        world_to_map,
        nav_bridge,
        spawn,
        RegisterEventHandler(OnProcessExit(target_action=spawn, on_exit=[jsb])),
        RegisterEventHandler(OnProcessExit(target_action=jsb, on_exit=[ddc])),
    ]

    if odom_source == 'ground_truth':
        actions.append(Node(
            package='robot_control',
            executable='slam_odom',
            output='screen',
            parameters=[{'use_sim_time': True, 'source': 'ground_truth'}],
        ))

    if slam_mapping:
        slam_node = Node(
            package='slam_toolbox',
            executable='async_slam_toolbox_node',
            name='slam_toolbox',
            output='screen',
            parameters=[
                os.path.join(pkg, 'config', 'slam_toolbox.yaml'),
                {'use_sim_time': True, 'mode': 'mapping', 'map_update_interval': 1.0},
            ],
        )
        actions.append(RegisterEventHandler(
            OnProcessExit(target_action=ddc, on_exit=[TimerAction(period=1.0, actions=[slam_node])])
        ))
    elif publish_map_odom:
        map_to_odom = Node(
            package='tf2_ros',
            executable='static_transform_publisher',
            name='map_to_odom_tf',
            arguments=[
                '--x', '0', '--y', '0', '--z', '0',
                '--roll', '0', '--pitch', '0', '--yaw', '0',
                '--frame-id', 'map', '--child-frame-id', 'odom',
            ],
            parameters=[sim_time],
        )
        actions.append(map_to_odom)

    rviz_cfg = arg('rviz_config') or os.path.join(pkg, 'rviz', 'slam.rviz')
    rviz = Node(
        package='rviz2',
        executable='rviz2',
        output='log',
        arguments=['-d', rviz_cfg],
        parameters=[sim_time],
        condition=IfCondition(LaunchConfiguration('rviz')),
    )
    actions.append(rviz)
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('robot_name', default_value='my_robot'),
        DeclareLaunchArgument('x', default_value='0.0'),
        DeclareLaunchArgument('y', default_value='0.0'),
        DeclareLaunchArgument('z', default_value='0.18'),
        DeclareLaunchArgument('yaw', default_value='0.0'),
        DeclareLaunchArgument('lidar_fov_deg', default_value='360'),
        DeclareLaunchArgument('lidar_samples', default_value='720'),
        DeclareLaunchArgument('noise_scale', default_value='1.0'),
        DeclareLaunchArgument('lidar_noise', default_value='1.0'),
        DeclareLaunchArgument('imu_noise', default_value='0.0'),
        DeclareLaunchArgument('gps_noise', default_value='0.0'),
        DeclareLaunchArgument('camera_noise', default_value='0.0'),
        DeclareLaunchArgument('odom_source', default_value='wheels',
                              description='wheels (padrao) ou ground_truth (apenas mapeamento limpo)'),
        DeclareLaunchArgument('slam_mapping', default_value='false',
                              description='Inicia slam_toolbox em modo mapping'),
        DeclareLaunchArgument('publish_static_map_odom', default_value='false',
                              description='Publica TF estatica map->odom apenas quando sem SLAM/AMCL'),
        DeclareLaunchArgument('rviz', default_value='false'),
        DeclareLaunchArgument('rviz_config', default_value=''),
        OpaqueFunction(function=_setup),
    ])
