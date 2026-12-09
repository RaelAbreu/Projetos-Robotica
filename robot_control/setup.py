import os
from glob import glob

from setuptools import find_packages, setup

package_name = 'robot_control'

setup(
    name=package_name,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', ['resource/' + package_name]),
        ('share/' + package_name, ['package.xml']),
        (os.path.join('share', package_name, 'launch'), glob('launch/*.py')),
        (os.path.join('share', package_name, 'urdf'), glob('urdf/*')),
        (os.path.join('share', package_name, 'config'), glob('config/*.yaml') + glob('config/*.xml')),
        (os.path.join('share', package_name, 'worlds'), glob('worlds/*.world')),
        (os.path.join('share', package_name, 'rviz'), glob('rviz/*.rviz')),
        (os.path.join('share', package_name, 'maps'), glob('maps/*')),
        (os.path.join('share', package_name, 'behavior_trees'), glob('behavior_trees/*.xml')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='aluno',
    maintainer_email='aluno@todo.todo',
    description='Controle de pose, missão, trajetória em 8, sensores, EKF e SLAM (Práticas 03 a 05.2).',
    license='Apache-2.0',
    tests_require=['pytest'],
    entry_points={
        'console_scripts': [
            'pose_controller = robot_control.pose_controller_node:main',
            'pose_controller_3m = robot_control.pose_controller_node:main_3m',
            'mission_follower = robot_control.mission_follower_node:main',
            'trajectory_follower = robot_control.trajectory_follower_node:main',
            'gps_to_xyz = robot_control.gps_to_xyz_node:main',
            'imu_noise = robot_control.imu_noise_node:main',
            'sensor_pose_estimator = robot_control.sensor_pose_estimator_node:main',
            'wheel_odom_noise = robot_control.wheel_odom_noise_node:main',
            'slam_odom = robot_control.slam_odom_node:main',
            'slam_eval = robot_control.slam_eval_node:main',
            'plot_slam = robot_control.plot_slam:main',
            'plot_results = robot_control.plot_results:main',
            'nav_bridge = robot_control.nav_bridge_node:main',
            'warehouse_planner = robot_control.warehouse_planner_node:main',
        ],
    },
)
