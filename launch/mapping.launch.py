"""PHASE 2 - SLAM mapping: simulation + slam_toolbox (+ autonomous explorer)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, TimerAction
from launch.conditions import IfCondition
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ams_simbot')
    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                          'vision': LaunchConfiguration('vision')}.items())
    slam = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(get_package_share_directory('slam_toolbox'),
                                                   'launch', 'online_async_launch.py')),
        launch_arguments={'slam_params_file': os.path.join(pkg, 'config', 'slam_toolbox.yaml'),
                          'use_sim_time': 'true'}.items())
    explorer = Node(package='ams_simbot', executable='reactive_explorer', output='screen',
                    condition=IfCondition(LaunchConfiguration('explore')),
                    parameters=[{'use_sim_time': True,
                                 'duration_s': LaunchConfiguration('duration')}])
    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('vision', default_value='false'),
        DeclareLaunchArgument('explore', default_value='true',
                              description='true: robot explores by itself; false: use teleop'),
        DeclareLaunchArgument('duration', default_value='1500.0',
                              description='autonomous exploration time limit [sim seconds], 0 = unlimited'),
        sim,
        TimerAction(period=9.0, actions=[slam]),          # robot + TF must exist first
        TimerAction(period=14.0, actions=[explorer]),
    ])
