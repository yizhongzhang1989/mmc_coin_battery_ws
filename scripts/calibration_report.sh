#!/usr/bin/env bash
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$station_root"
toolkit_root="$(.venv-vision/bin/python - <<'PY'
import json
from scripts.dependencies import ROOT, resolve
manifest = json.loads((ROOT / 'config/dependencies.json').read_text())
dependency = next(item for item in manifest['dependencies'] if item['name'] == 'industry_cv')
print(resolve(dependency) / 'third_party/camera_calibration_toolkit')
PY
)"
exec .venv-vision/bin/python -m mmc_coin_battery_station.calibration.report \
  --toolkit-root "$toolkit_root" "$@"
