#!/usr/bin/env bash
set -eo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
# Record only declared underlays in install/setup.bash, never a caller's old
# workspace or temporary experimental install. This affects the build shell only.
unset AMENT_PREFIX_PATH CMAKE_PREFIX_PATH COLCON_PREFIX_PATH PYTHONPATH LD_LIBRARY_PATH
source /opt/ros/humble/setup.bash
if [[ -f "$station_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash" ]]; then
  source "$station_root/.runtime/ros_deps/opt/ros/humble/share/control_msgs/local_setup.bash"
fi
cd "$station_root"
runtime_ros_paths="$(python3 scripts/runtime_projects.py --ros)"
mapfile -t runtime_ros_roots <<< "$runtime_ros_paths"
export CMAKE_BUILD_PARALLEL_LEVEL="${CMAKE_BUILD_PARALLEL_LEVEL:-4}"
export MAKEFLAGS="${MAKEFLAGS:--j$CMAKE_BUILD_PARALLEL_LEVEL}"
/usr/bin/colcon build --symlink-install --base-paths \
  templates/station_reference/ros2 ros2 "${runtime_ros_roots[@]}" \
  --packages-up-to mmc_coin_battery_station --parallel-workers 2 \
  --cmake-args -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DPython3_EXECUTABLE=/usr/bin/python3
