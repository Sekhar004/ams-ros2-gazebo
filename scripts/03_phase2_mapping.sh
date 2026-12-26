#!/usr/bin/env bash
# PHASE 2: SLAM mapping. Use explore:=false for teleoperation or a separate explorer.
source "$(dirname "$0")/env.sh"
ros2 launch ams_simbot mapping.launch.py "$@"
