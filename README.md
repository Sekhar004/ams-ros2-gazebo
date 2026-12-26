# ams_simbot ROS 2 package

This is the ROS 2 `ament_python` package used by the AMS workspace.

It contains the Python nodes, launch descriptions, configuration, Gazebo world,
Waffle Pi model and occupancy-grid maps.

For full installation, build, launch and collaboration instructions, see the
workspace-level [`README.md`](../../README.md).

Build from the workspace root (`~/ams_ws`) with:

```bash
colcon build --symlink-install --packages-select ams_simbot
source install/setup.bash
```
