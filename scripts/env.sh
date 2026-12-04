#!/usr/bin/env bash
# Source this script; never starts devices. Existing domain selection takes precedence.
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$station_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash" ]]; then
  source "$station_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash"
fi
if [[ -f "$station_root/install/setup.bash" ]]; then
  source "$station_root/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export MKL_NUM_THREADS="${MKL_NUM_THREADS:-1}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$station_root/templates/station_reference/ros2/station_runtime/station_runtime/data/cyclonedds.xml}"
export MMC_STATION_ROOT="$station_root"
export MMC_STATION_CONFIG="${MMC_STATION_CONFIG:-$station_root/config/workstation.json}"
export MMC_DEPENDENCIES_FILE="${MMC_DEPENDENCIES_FILE:-$station_root/config/dependencies.json}"
if [[ -x "$station_root/.venv-vision/bin/python" ]]; then
  export MMC_STATION_PYTHON="${MMC_STATION_PYTHON:-$station_root/.venv-vision/bin/python}"
else
  export MMC_STATION_PYTHON="${MMC_STATION_PYTHON:-$station_root/.venv/bin/python}"
fi
