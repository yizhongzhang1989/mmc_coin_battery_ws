"""Real controller simulation backends, isolated DDS and no HTTP command transport."""

import json
import os
import subprocess
from pathlib import Path

import pytest
from station_runtime.deployment import resolve_dependency

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

pytestmark = pytest.mark.ros


@pytest.mark.parametrize("model", ["nero", "piper"])
def test_native_controller_ros_transactions_preserve_lease_and_recovery(model):
    root = Path(__file__).parents[2]
    dependency = resolve_dependency(root / "config/dependencies.json", model + "_control")
    python = dependency / ".venv/bin/python"
    assert python.is_file(), "bootstrap_controllers.sh is required for native integration"
    result = subprocess.run(
        [str(python), str(Path(__file__).parent / "fixtures/exercise_ros_control.py"), model],
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    report = json.loads(result.stdout.strip().splitlines()[-1])
    assert report == {
        "model": model,
        "backend": "sim",
        "ros_transactions": "passed",
        "http_calls": 0,
    }
