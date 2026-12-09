#!/usr/bin/env bash
# Source this script; never starts devices. Existing domain selection takes precedence.
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
if [[ -f "$station_root/install/mmc_coin_battery_environment/share/mmc_coin_battery_environment/package.xml" ]]; then
  source "$station_root/install/setup.bash"
  return $?
fi
# Compatibility before the first full workspace build.
source /opt/ros/humble/setup.bash
if [[ -f "$station_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash" ]]; then
  source "$station_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash"
fi
if [[ -f "$station_root/install/setup.bash" ]]; then
  source "$station_root/install/setup.bash"
fi
export MMC_STATION_CONFIG="${MMC_STATION_CONFIG:-$station_root/config/workstation.json}"
station_ros_domain="$(python3 - "$MMC_STATION_CONFIG" "${ROS_DOMAIN_ID-}" <<'PY'
import json, sys
with open(sys.argv[1]) as source:
    configured = json.load(source).get('ros_domain_id', 42)
value = sys.argv[2] if sys.argv[2] else configured
if isinstance(value, bool) or not str(value).isdigit() or not 0 <= int(value) <= 232:
    raise SystemExit('Station ROS_DOMAIN_ID must be an integer within 0..232')
print(int(value))
PY
)" || return 1
export ROS_DOMAIN_ID="$station_ros_domain"
unset station_ros_domain
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_cyclonedds_cpp}"
export OPENBLAS_NUM_THREADS="${OPENBLAS_NUM_THREADS:-1}"
export OMP_NUM_THREADS="${OMP_NUM_THREADS:-1}"
export MKL_NUM_THREADS="${MKL_NUM_THREADS:-1}"
export CYCLONEDDS_URI="${CYCLONEDDS_URI:-file://$station_root/templates/station_reference/ros2/station_runtime/station_runtime/data/cyclonedds.xml}"
export MMC_STATION_ROOT="$station_root"
export MMC_DEPENDENCIES_FILE="${MMC_DEPENDENCIES_FILE:-$station_root/config/dependencies.json}"
if [[ -x "$station_root/.venv-vision/bin/python" ]]; then
  export MMC_STATION_PYTHON="${MMC_STATION_PYTHON:-$station_root/.venv-vision/bin/python}"
else
  export MMC_STATION_PYTHON="${MMC_STATION_PYTHON:-$station_root/.venv/bin/python}"
fi
