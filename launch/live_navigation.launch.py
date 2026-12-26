import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, TimerAction
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ams_simbot')
    params = os.path.join(pkg, 'config', 'nav2_params.yaml')

    sim_time = {'use_sim_time': True}
    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]

    def nav2_node(package, executable, name, remaps=None):
        return Node(
            package=package,
            executable=executable,
            name=name,
            output='screen',
            parameters=[params, sim_time],
            remappings=tf_remap + (remaps or [])
        )

    navigation = [
        nav2_node(
            'nav2_controller', 'controller_server',
            'controller_server',
            [('cmd_vel', 'cmd_vel_nav')]
        ),
        nav2_node('nav2_smoother', 'smoother_server', 'smoother_server'),
        nav2_node('nav2_planner', 'planner_server', 'planner_server'),
        nav2_node(
            'nav2_behaviors', 'behavior_server',
            'behavior_server',
            [('cmd_vel', 'cmd_vel_nav')]
        ),
        nav2_node('nav2_bt_navigator', 'bt_navigator', 'bt_navigator'),
        nav2_node(
            'nav2_waypoint_follower', 'waypoint_follower',
            'waypoint_follower'
        ),
        nav2_node(
            'nav2_velocity_smoother', 'velocity_smoother',
            'velocity_smoother',
            [
                ('cmd_vel', 'cmd_vel_nav'),
                ('cmd_vel_smoothed', 'cmd_vel')
            ]
        ),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_navigation',
            output='screen',
            parameters=[
                sim_time,
                {
                    'autostart': True,
                    'bond_timeout': 0.0,
                    'node_names': [
                        'controller_server',
                        'smoother_server',
                        'planner_server',
                        'behavior_server',
                        'bt_navigator',
                        'waypoint_follower',
                        'velocity_smoother'
                    ]
                }
            ]
        )
    ]

    # optional: run the logged waypoint mission on the live SLAM map (goals picked from /map)
    mission = Node(
        package='ams_simbot', executable='waypoint_mission', output='screen',
        condition=IfCondition(LaunchConfiguration('mission')),
        parameters=[sim_time, {'localizer': 'none', 'waypoint_source': 'auto', 'n_auto': 5}])

    return LaunchDescription([
        DeclareLaunchArgument('mission', default_value='false',
                              description='true: drive an automatic 5-goal mission and log results'),
        *navigation,
        TimerAction(period=10.0, actions=[mission]),
    ])
