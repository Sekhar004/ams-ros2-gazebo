# Sourced by project scripts. Workspace root defaults to ~/ams_ws.
# Override with: export AMS_WS=/path/to/ams_ws
export AMS_WS="${AMS_WS:-$HOME/ams_ws}"

if [[ -z "${ROS_DISTRO:-}" ]]; then
  if [[ -d /opt/ros/lyrical ]]; then
    _ams_ros_distro=lyrical
  elif [[ -d /opt/ros/jazzy ]]; then
    _ams_ros_distro=jazzy
  else
    _ams_ros_distro="$(find /opt/ros -mindepth 1 -maxdepth 1 -type d -printf '%f\\n' 2>/dev/null | sort -V | tail -n 1)"
  fi
  if [[ -n "${_ams_ros_distro}" && -f "/opt/ros/${_ams_ros_distro}/setup.bash" ]]; then
    source "/opt/ros/${_ams_ros_distro}/setup.bash"
  else
    echo "No ROS 2 installation found under /opt/ros. Source ROS 2 first."
    return 1 2>/dev/null || exit 1
  fi
fi

if [[ -f "$AMS_WS/install/setup.bash" ]]; then
  source "$AMS_WS/install/setup.bash"
else
  echo "Workspace not built. Run: cd $AMS_WS && colcon build --symlink-install"
fi

export AMS_REPO="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
