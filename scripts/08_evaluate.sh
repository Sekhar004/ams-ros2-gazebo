#!/usr/bin/env bash
# Map accuracy vs ground truth + mission plots -> ~/ams_results/*.png   (needs python3-scipy, python3-matplotlib)
source "$(dirname "$0")/env.sh"
python3 "$AMS_REPO/tools/compare_maps.py" "${1:-$AMS_REPO/maps/ams_arena_slam.yaml}"
python3 "$AMS_REPO/tools/plot_results.py"
