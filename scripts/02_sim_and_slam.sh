#!/usr/bin/env bash
# TERMINAL 1 - Gazebo + robot + slam_toolbox (+ RViz).  explore:=false => you (or the frontier explorer) drive.
source "$(dirname "$0")/env.sh"
ros2 launch ams_simbot mapping.launch.py gui:=true rviz:=true explore:=false "$@"
