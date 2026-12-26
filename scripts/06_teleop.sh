#!/usr/bin/env bash
# Manual keyboard teleoperation. Do not run alongside another velocity controller.
source "$(dirname "$0")/env.sh"
ros2 run teleop_twist_keyboard teleop_twist_keyboard --ros-args -p use_sim_time:=true
