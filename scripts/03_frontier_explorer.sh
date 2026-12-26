#!/usr/bin/env bash
# TERMINAL 2 - autonomous exploration (frontier based) while SLAM builds the map.
source "$(dirname "$0")/env.sh"
ros2 run ams_simbot frontier_explorer --ros-args -p use_sim_time:=true "$@"
