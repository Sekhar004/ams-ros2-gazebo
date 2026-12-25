# Autonomous Mobile Systems (AMS)

ROS 2 and Gazebo simulation project featuring a TurtleBot3 Waffle Pi.

## Features
- Custom Gazebo arena
- Waffle Pi robot simulation
- LiDAR, camera and IMU sensors
- ROS-Gazebo integration
- SLAM Toolbox mapping
- Nav2 autonomous navigation
- Frontier-based exploration
- Waypoint missions
- Saved occupancy-grid maps

## Project structure
- ams_simbot/ - Python ROS 2 nodes
- launch/ - Launch files
- config/ - SLAM, Nav2 and bridge settings
- worlds/ - Gazebo world
- models/ - Robot model
- maps/ - Saved maps

## Development environment
- Ubuntu 26.04.1 LTS (WSL2)
- ROS 2 Lyrical
- Gazebo Jetty
- Python 3
- colcon

## Build
    source /opt/ros/lyrical/setup.bash
    cd ~/ams_ws
    rosdep install --from-paths src --ignore-src -r -y
    colcon build --symlink-install
    source install/setup.bash

## Start simulation and SLAM
    ros2 launch ams_simbot mapping.launch.py gui:=true rviz:=false explore:=false

## Start live Nav2
In a second terminal, while simulation and SLAM are running:

    source /opt/ros/lyrical/setup.bash
    cd ~/ams_ws
    source install/setup.bash
    ros2 launch ams_simbot live_navigation.launch.py

## Notes
- Start simulation and SLAM before launching live Nav2.
- Do not start a second Gazebo simulation alongside the first.
- Live Nav2 uses the map published by SLAM.
- Each collaborator must install dependencies on their own computer.

## Project status
Academic project under active development and testing.
