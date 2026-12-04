#!/usr/bin/env bash
set -euo pipefail
station_root="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
exec bash "$station_root/scripts/vision_capture.sh" "$@"
