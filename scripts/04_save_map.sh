#!/usr/bin/env bash
# Save the current SLAM map.  Usage: ./scripts/04_save_map.sh [name]   -> ~/ams_maps/<name>.yaml/.pgm
source "$(dirname "$0")/env.sh"
NAME=${1:-ams_slam_map}; mkdir -p "$HOME/ams_maps"
ros2 run nav2_map_server map_saver_cli -f "$HOME/ams_maps/$NAME" --ros-args -p use_sim_time:=true
echo "Saved $HOME/ams_maps/$NAME.yaml  (copy into maps/ and commit if it is a good one!)"
