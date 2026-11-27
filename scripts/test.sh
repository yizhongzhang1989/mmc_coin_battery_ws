#!/usr/bin/env bash
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$station_root"
.venv/bin/python -m ruff check .
.venv/bin/python -m ruff format --check .
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 .venv/bin/python -m pytest tests/unit -q "$@"
