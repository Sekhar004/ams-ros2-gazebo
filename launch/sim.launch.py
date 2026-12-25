"""Gazebo Harmonic + TurtleBot3 Waffle Pi in the AMS arena (+ ROS 2 bridge, TF)."""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, TimerAction
from launch.conditions import IfCondition, UnlessCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('ams_simbot')
    world = os.path.join(pkg, 'worlds', 'ams_arena.sdf')
    model = os.path.join(pkg, 'models', 'waffle_pi', 'model.sdf')
    bridge_cfg = os.path.join(pkg, 'config', 'bridge.yaml')

    gui = LaunchConfiguration('gui')
    rviz = LaunchConfiguration('rviz')
    vision = LaunchConfiguration('vision')
    sim_time = {'use_sim_time': True}

    def static_tf(x, y, z, parent, child):
        return Node(package='tf2_ros', executable='static_transform_publisher',
                    arguments=['--x', str(x), '--y', str(y), '--z', str(z),
                               '--roll', '0', '--pitch', '0', '--yaw', '0',
                               '--frame-id', parent, '--child-frame-id', child],
                    output='log')

    return LaunchDescription([
        DeclareLaunchArgument('gui', default_value='true', description='Show Gazebo GUI'),
        DeclareLaunchArgument('rviz', default_value='false', description='Start RViz2'),
        DeclareLaunchArgument('vision', default_value='false', description='Start colour-marker vision node'),

        # --- Gazebo Harmonic ---
        ExecuteProcess(cmd=['gz', 'sim', '-r', world], output='screen', condition=IfCondition(gui)),
        ExecuteProcess(cmd=['gz', 'sim', '-r', '-s', '--headless-rendering', world], output='screen',
                       condition=UnlessCondition(gui)),

        # --- spawn robot at the arena centre (0,0) after Gazebo is up ---
        TimerAction(period=6.0, actions=[
            Node(package='ros_gz_sim', executable='create', output='screen',
                 arguments=['-world', 'ams_arena', '-name', 'waffle_pi', '-file', model,
                            '-x', '0.0', '-y', '0.0', '-z', '0.01', '-Y', '0.0']),
        ]),

        # --- ROS <-> Gazebo bridge ---
        Node(package='ros_gz_bridge', executable='parameter_bridge', output='screen',
             parameters=[{'config_file': bridge_cfg}, sim_time]),

        # --- robot TF tree (odom->base_footprint comes from Gazebo's DiffDrive) ---
        static_tf(0.0, 0.0, 0.010, 'base_footprint', 'base_link'),
        static_tf(-0.064, 0.0, 0.140, 'base_link', 'base_scan'),
        static_tf(-0.032, 0.0, 0.058, 'base_link', 'imu_link'),
        static_tf(0.150, 0.0, 0.080, 'base_link', 'camera_link'),

        # --- optional ---
        Node(package='rviz2', executable='rviz2', output='log', condition=IfCondition(rviz),
             arguments=['-d', os.path.join(get_package_share_directory('nav2_bringup'), 'rviz', 'nav2_default_view.rviz')],
             parameters=[sim_time]),
        Node(package='ams_simbot', executable='vision_detector', output='screen',
             condition=IfCondition(vision), parameters=[sim_time]),
    ])
