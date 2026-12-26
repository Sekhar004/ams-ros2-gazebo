#!/usr/bin/env bash
# Nav2 on the LIVE SLAM map. Run AFTER ./scripts/02_sim_and_slam.sh is up.  Add mission:=true for the logged auto-mission.
source "$(dirname "$0")/env.sh"
ros2 launch ams_simbot live_navigation.launch.py "$@"
