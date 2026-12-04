#!/usr/bin/env bash
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$station_root"
runtime_projects=()
while IFS= read -r project; do runtime_projects+=(-e "$project"); done < <(python3 scripts/runtime_projects.py)
if command -v uv >/dev/null 2>&1; then
  if [[ ! -x .venv/bin/python ]]; then
    uv venv --python /usr/bin/python3 --system-site-packages .venv
  fi
  uv pip install --python .venv/bin/python -r requirements-dev.txt \
    "${runtime_projects[@]}" \
    -e templates/station_reference/ros2/station_runtime -e ros2/mmc_coin_battery_station
else
  if [[ ! -x .venv/bin/python ]]; then python3 -m venv --system-site-packages .venv; fi
  .venv/bin/python -m pip install -r requirements-dev.txt \
    "${runtime_projects[@]}" \
    -e templates/station_reference/ros2/station_runtime -e ros2/mmc_coin_battery_station
fi
