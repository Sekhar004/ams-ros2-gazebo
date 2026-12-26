"""PHASE 3 - Autonomous navigation: simulation + Nav2 (AMCL localisation on a saved map)
   + optional waypoint mission with performance logging."""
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
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')
    sim_time = {'use_sim_time': True}
    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    sim = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(pkg, 'launch', 'sim.launch.py')),
        launch_arguments={'gui': LaunchConfiguration('gui'), 'rviz': LaunchConfiguration('rviz'),
                          'vision': LaunchConfiguration('vision')}.items())

    def nav2_node(pkg_name, exe, name, extra_params=None, remaps=None):
        return Node(package=pkg_name, executable=exe, name=name, output='screen',
                    parameters=[params, sim_time] + (extra_params or []),
                    remappings=tf_remap + (remaps or []))

    localization = [
        nav2_node('nav2_map_server', 'map_server', 'map_server',
                  [{'yaml_filename': LaunchConfiguration('map')}]),
        nav2_node('nav2_amcl', 'amcl', 'amcl'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[sim_time, {'autostart': True, 'bond_timeout': 0.0,
                                    'node_names': ['map_server', 'amcl']}]),
    ]
    navigation = [
        nav2_node('nav2_controller', 'controller_server', 'controller_server',
                  remaps=[('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_smoother', 'smoother_server', 'smoother_server'),
        nav2_node('nav2_planner', 'planner_server', 'planner_server'),
        nav2_node('nav2_behaviors', 'behavior_server', 'behavior_server',
                  remaps=[('cmd_vel', 'cmd_vel_nav')]),
        nav2_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav2_node('nav2_waypoint_follower', 'waypoint_follower', 'waypoint_follower'),
        nav2_node('nav2_velocity_smoother', 'velocity_smoother', 'velocity_smoother',
                  remaps=[('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', 'cmd_vel')]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[sim_time, {'autostart': True, 'bond_timeout': 0.0,
                                    'node_names': ['controller_server', 'smoother_server', 'planner_server',
                                                   'behavior_server', 'bt_navigator', 'waypoint_follower',
                                                   'velocity_smoother']}]),
    ]
    mission = Node(package='ams_simbot', executable='waypoint_mission', output='screen',
                   condition=IfCondition(LaunchConfiguration('mission')),
                   parameters=[os.path.join(pkg, 'config', 'waypoints.yaml'), sim_time,
                               {'localizer': 'amcl', 'waypoint_source': LaunchConfiguration('waypoints')}])

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('vision', default_value='false'),
        DeclareLaunchArgument('mission', default_value='false', description='run the 5-waypoint mission'),
        DeclareLaunchArgument('waypoints', default_value='file',
                              description="'file' = config/waypoints.yaml, 'auto' = picked from the map"),
        DeclareLaunchArgument('map', default_value=os.path.join(pkg, 'maps', 'ams_arena_slam.yaml'),
                              description='map yaml (default: ground-truth map; use your SLAM map!)'),
        sim,
        TimerAction(period=10.0, actions=localization),
        TimerAction(period=12.0, actions=navigation),
        TimerAction(period=22.0, actions=[mission]),
    ])
