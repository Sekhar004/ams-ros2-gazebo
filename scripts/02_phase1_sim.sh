#!/usr/bin/env bash
# PHASE 1: world + robot only. Test sensors / driving manually.
source "$(dirname "$0")/env.sh"
ros2 launch ams_simbot sim.launch.py rviz:=true vision:=true "$@"
