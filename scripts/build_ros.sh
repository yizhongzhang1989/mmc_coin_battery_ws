#!/usr/bin/env bash
set -eo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
cd "$station_root"
mapfile -t runtime_ros_roots < <(python3 scripts/runtime_projects.py --ros)
/usr/bin/colcon build --symlink-install --base-paths \
  templates/station_reference/ros2 ros2 "${runtime_ros_roots[@]}" --packages-up-to mmc_coin_battery_station
