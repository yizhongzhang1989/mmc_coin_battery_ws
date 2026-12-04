#!/usr/bin/env bash
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$station_root"
set +u
source /opt/ros/humble/setup.bash
set -u
toolkit_root="$(python3 - <<'PY'
import json
from scripts.dependencies import ROOT, resolve
manifest = json.loads((ROOT / 'config/dependencies.json').read_text())
item = next(d for d in manifest['dependencies'] if d['name'] == 'industry_cv')
print(resolve(item) / 'third_party/camera_calibration_toolkit')
PY
)"
exec .venv-vision/bin/python -m mmc_coin_battery_station.calibration.current_capture \
  --toolkit-root "$toolkit_root" "$@"
