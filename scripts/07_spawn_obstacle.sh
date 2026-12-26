#!/usr/bin/env bash
# Drop a NEW unknown box in the arena while the robot navigates (tests re-planning).
# Usage: ./scripts/07_spawn_obstacle.sh [x] [y] [name]     default: 1.0 -1.0 block_1
source "$(dirname "$0")/env.sh"
X=${1:-1.0}; Y=${2:--1.0}; N=${3:-block_1}
ros2 run ros_gz_sim create -world ams_arena -name "$N" -x "$X" -y "$Y" -z 0.25 -string "<sdf version='1.9'>
<model name='$N'><static>true</static><link name='l'>
<collision name='c'><geometry><box><size>0.5 0.5 0.5</size></box></geometry></collision>
<visual name='v'><geometry><box><size>0.5 0.5 0.5</size></box></geometry>
<material><ambient>0.6 0 0.6 1</ambient><diffuse>0.6 0 0.6 1</diffuse></material></visual>
</link></model></sdf>"
