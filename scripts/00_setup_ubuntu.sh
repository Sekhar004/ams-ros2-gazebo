#!/usr/bin/env bash
# Install project dependencies for an already-installed ROS 2 distribution.
set -euo pipefail

if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ -d /opt/ros/lyrical ]]; then
    ROS_DISTRO=lyrical
  else
    echo "ROS_DISTRO is not set. Source your ROS 2 setup.bash first."
    echo "Example: source /opt/ros/lyrical/setup.bash"
    exit 1
  fi
fi

if [[ ! -f "/opt/ros/${ROS_DISTRO}/setup.bash" ]]; then
  echo "ROS 2 ${ROS_DISTRO} was not found under /opt/ros."
  exit 1
fi

echo "Installing AMS dependencies for ROS 2 ${ROS_DISTRO}."
sudo apt update
sudo apt install -y \
  "ros-${ROS_DISTRO}-ros-gz" \
  "ros-${ROS_DISTRO}-navigation2" \
  "ros-${ROS_DISTRO}-nav2-bringup" \
  "ros-${ROS_DISTRO}-nav2-simple-commander" \
  "ros-${ROS_DISTRO}-slam-toolbox" \
  "ros-${ROS_DISTRO}-nav2-map-server" \
  "ros-${ROS_DISTRO}-teleop-twist-keyboard" \
  "ros-${ROS_DISTRO}-rviz2" \
  "ros-${ROS_DISTRO}-tf2-ros" \
  "ros-${ROS_DISTRO}-rqt-image-view" \
  python3-colcon-common-extensions python3-numpy python3-scipy \
  python3-matplotlib python3-yaml

echo "Dependencies installed. Next run: ./scripts/01_build.sh"
