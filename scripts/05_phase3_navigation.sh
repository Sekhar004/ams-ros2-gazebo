#!/usr/bin/env bash
# PHASE 3: Nav2 on a saved map. Use map:=/path/to/map.yaml to override the default.
source "$(dirname "$0")/env.sh"
ros2 launch ams_simbot navigation.launch.py "$@"
