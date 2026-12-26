#!/usr/bin/env bash
# Gazebo + AMCL + Nav2 on the saved SLAM map (default maps/ams_arena_slam.yaml) + logged mission.
#   ./scripts/05_navigation_on_saved_map.sh                      # fixed waypoints from config/waypoints.yaml
#   ./scripts/05_navigation_on_saved_map.sh waypoints:=auto      # waypoints picked automatically from the map
#   ./scripts/05_navigation_on_saved_map.sh mission:=false       # only start Nav2, give goals in RViz
source "$(dirname "$0")/env.sh"
ros2 launch ams_simbot navigation.launch.py mission:=true "$@"
