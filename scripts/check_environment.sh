#!/usr/bin/env bash
source "$(dirname "$0")/env.sh" 2>/dev/null
ok(){ echo "  [OK]   $1"; }; bad(){ echo "  [FAIL] $1"; }
[ -n "$ROS_DISTRO" ] && ok "ROS 2 $ROS_DISTRO" || bad "ROS 2 not sourced"
command -v gz >/dev/null && ok "gz: $(gz sim --versions 2>/dev/null | head -1)" || bad "gz not found"
for p in ams_simbot ros_gz_sim ros_gz_bridge nav2_bringup slam_toolbox nav2_simple_commander nav2_amcl nav2_map_server; do
  ros2 pkg prefix $p >/dev/null 2>&1 && ok "package $p" || bad "package $p"
done
python3 -c "import numpy, scipy, matplotlib, yaml" 2>/dev/null && ok "python: numpy scipy matplotlib yaml" || bad "sudo apt install python3-numpy python3-scipy python3-matplotlib python3-yaml"
