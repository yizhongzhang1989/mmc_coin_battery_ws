"""One standard setup script exposes the complete station from a fresh shell."""

import json
import os
import subprocess
from pathlib import Path

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

ROOT = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.ros


def test_plain_install_setup_from_outside_workspace(tmp_path):
    # No inherited ROS overlay, Python path, station setting or temporary build.
    env = {key: os.environ[key] for key in ("PATH", "HOME")}
    env.update(ROS_DOMAIN_ID=os.environ["ROS_DOMAIN_ID"], ROS_LOCALHOST_ONLY="1")
    command = """
set -e
source "$1/install/setup.bash"
python3 - <<'PY'
import json, os
from ament_index_python.packages import get_package_prefix
from control_msgs.action import FollowJointTrajectory
from piper_x_interfaces.srv import ControlledStartup
from piper_x_driver.configuration import FleetConfig, default_config_path
import piper_x_driver._core
assert FleetConfig(default_config_path()).arms
print(json.dumps({
    'driver': get_package_prefix('piper_x_driver'),
    'interfaces': get_package_prefix('piper_x_interfaces'),
    'spacemouse': get_package_prefix('spacemouse'),
    'spacenav': get_package_prefix('spacenav'),
    'config': os.environ['MMC_STATION_CONFIG'],
    'domain': os.environ['ROS_DOMAIN_ID'],
    'python': os.environ['MMC_STATION_PYTHON'],
}))
PY
ros2 launch piper_x_driver all_arms.launch.py --show-args >/dev/null
ros2 launch mmc_coin_battery_station robot.launch.py --show-args >/dev/null
ros2 launch spacemouse spacemouse.launch.py dashboard_port:=8080 --show-args >/dev/null
"""
    result = subprocess.run(
        ["bash", "--noprofile", "--norc", "-c", command, "--", str(ROOT)],
        cwd=tmp_path,
        env=env,
        capture_output=True,
        text=True,
        timeout=30,
    )
    assert result.returncode == 0, result.stdout + result.stderr
    state = json.loads(result.stdout)
    assert state["driver"] == str(ROOT / "install/piper_x_driver")
    assert state["interfaces"] == str(ROOT / "install/piper_x_interfaces")
    assert state["spacemouse"] == str(ROOT / "install/spacemouse")
    assert state["spacenav"] == str(ROOT / "install/spacenav")
    assert state["config"] == str(ROOT / "config/workstation.json")
    assert state["domain"] == env["ROS_DOMAIN_ID"]
    assert Path(state["python"]).is_file()
