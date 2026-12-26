#!/usr/bin/env bash
# Build the workspace (repo must live at  $AMS_WS/src/ams_simbot)
source "$(dirname "$0")/env.sh"
cd "$AMS_WS" && colcon build --symlink-install --packages-select ams_simbot && echo "BUILD OK - now open a NEW terminal or: source $AMS_WS/install/setup.bash"
