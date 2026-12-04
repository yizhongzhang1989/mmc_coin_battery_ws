#!/usr/bin/env bash
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$station_root"
if [[ $# -gt 1 || ( $# -eq 1 && "$1" != "--robot" ) ]]; then
  echo 'Usage: bash scripts/bootstrap_vision.sh [--robot]' >&2
  exit 2
fi
vision_root="$(python3 - <<'PY'
import json
from scripts.dependencies import ROOT, resolve
manifest = json.loads((ROOT / 'config/dependencies.json').read_text())
dependency = next(item for item in manifest['dependencies'] if item['name'] == 'industry_cv')
root = resolve(dependency)
if not (root / 'third_party/camera_calibration_toolkit/core/__init__.py').is_file():
    raise SystemExit('Initialize nested submodules: git submodule update --init --recursive')
print(root)
PY
)"
projects=(-e "${vision_root}[dev,calibration,reconstruction]"
  -e templates/station_reference/ros2/station_runtime -e ros2/mmc_coin_battery_station)
while IFS= read -r project; do projects+=(-e "$project"); done < <(python3 scripts/runtime_projects.py --vision)
if [[ "${1:-}" == "--robot" ]]; then
  robot_root="$(python3 - <<'PY'
import json
from scripts.dependencies import ROOT, resolve
manifest = json.loads((ROOT / 'config/dependencies.json').read_text())
item = next(d for d in manifest['dependencies'] if d['name'] == 'robot_application_toolkit')
print(resolve(item) / item['python_project'])
PY
)"
  projects+=(-e "$robot_root")
fi
if command -v uv >/dev/null 2>&1; then
  if [[ ! -x .venv-vision/bin/python ]]; then uv venv --python /usr/bin/python3 .venv-vision; fi
  uv pip install --python .venv-vision/bin/python -r requirements-dev.txt -r requirements-vision.txt \
    "${projects[@]}"
else
  if [[ ! -x .venv-vision/bin/python ]]; then python3 -m venv .venv-vision; fi
  .venv-vision/bin/python -m pip install -r requirements-dev.txt -r requirements-vision.txt \
    "${projects[@]}"
fi
