#!/usr/bin/env bash
# Source this script; never starts devices. Existing domain selection takes precedence.
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
source /opt/ros/humble/setup.bash
if [[ -f "$station_root/install/setup.bash" ]]; then
  source "$station_root/install/setup.bash"
fi
export ROS_DOMAIN_ID="${ROS_DOMAIN_ID:-42}"
