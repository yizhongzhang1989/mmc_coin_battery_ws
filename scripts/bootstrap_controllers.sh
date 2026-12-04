#!/usr/bin/env bash
# Install dependency-local Python environments only; never start a controller or CAN driver.
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$station_root"
python3 scripts/dependencies.py --require-all >/dev/null
mapfile -t controller_projects < <(python3 - <<'PY'
import json
from scripts.dependencies import ROOT, resolve
items = json.loads((ROOT / 'config/dependencies.json').read_text())['dependencies']
for name in ['robot_application_toolkit', 'nero_control', 'piper_control']:
    item = next(d for d in items if d['name'] == name)
    print(resolve(item) / item['python_project'])
PY
)
robot_toolkit="${controller_projects[0]}"
runtime_projects=()
while IFS= read -r project; do runtime_projects+=(-e "$project"); done < <(python3 scripts/runtime_projects.py)
for controller_project in "${controller_projects[@]:1}"; do
  if command -v uv >/dev/null 2>&1; then
    if [[ ! -x "$controller_project/.venv/bin/python" ]]; then
      uv venv --python /usr/bin/python3 "$controller_project/.venv"
    fi
    uv pip install --python "$controller_project/.venv/bin/python" \
      "${runtime_projects[@]}" \
      -e "${robot_toolkit}[calibration]" -e "${controller_project}[dev]"
  else
    if [[ ! -x "$controller_project/.venv/bin/python" ]]; then
      python3 -m venv "$controller_project/.venv"
    fi
    "$controller_project/.venv/bin/python" -m pip install \
      "${runtime_projects[@]}" \
      -e "${robot_toolkit}[calibration]" -e "${controller_project}[dev]"
  fi
done
