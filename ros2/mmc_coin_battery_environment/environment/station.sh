# Sourced by the generated ROS setup scripts. Reads configuration only.
_mmc_station_prefix="${COLCON_CURRENT_PREFIX:-$AMENT_CURRENT_PREFIX}"
_mmc_station_exports="$(python3 "$_mmc_station_prefix/share/mmc_coin_battery_environment/configure_environment.py" "$_mmc_station_prefix")"
_mmc_station_result=$?
if [ "$_mmc_station_result" -ne 0 ]; then
  unset _mmc_station_exports _mmc_station_result _mmc_station_prefix
  return 1
fi
eval "$_mmc_station_exports"
unset _mmc_station_exports _mmc_station_result _mmc_station_prefix

# Optional user-directory ROS dependency installed by the bootstrap scripts.
# Its setup is part of the workstation environment, never a caller prerequisite.
_mmc_ros_extras="${MMC_STATION_ROOT:-}/.runtime/ros_deps/opt/ros/humble"
if [ -n "${MMC_STATION_ROOT:-}" ] && [ -f "$_mmc_ros_extras/share/control_msgs/local_setup.sh" ]; then
  _mmc_saved_ament_prefix="${AMENT_CURRENT_PREFIX-}"
  AMENT_CURRENT_PREFIX="$_mmc_ros_extras"
  . "$_mmc_ros_extras/share/control_msgs/local_setup.sh"
  AMENT_CURRENT_PREFIX="$_mmc_saved_ament_prefix"
  unset _mmc_saved_ament_prefix
fi
unset _mmc_ros_extras
