"""Station configuration survives normal ROS setup and relocated installation."""

import importlib.util
import json
import os
import shlex
import subprocess
from pathlib import Path

import pytest

ROOT = Path(__file__).resolve().parents[2]
SCRIPT = ROOT / "ros2/mmc_coin_battery_environment/configure_environment.py"
spec = importlib.util.spec_from_file_location("station_environment_hook", SCRIPT)
hook = importlib.util.module_from_spec(spec)
spec.loader.exec_module(hook)


def installation(tmp_path):
    root = tmp_path / "station with spaces"
    (root / "config").mkdir(parents=True)
    (root / "config/dependencies.json").write_text(
        json.dumps(
            {
                "dependencies": [
                    {
                        "name": "piper_control",
                        "submodule_path": "third_party/piper_control",
                        "env": "MMC_PIPER_CONTROL_PATH",
                    }
                ]
            }
        )
    )
    (root / "config/workstation.json").write_text('{"ros_domain_id": 42}')
    prefix = root / "install/mmc_coin_battery_environment"
    share = prefix / "share/mmc_coin_battery_environment"
    (share / "config").mkdir(parents=True)
    (share / "workspace_path.txt").write_text("../..\n")
    (share / "config/workstation.json").write_text('{"ros_domain_id": 93}')
    return root, prefix, share


def test_source_workspace_and_explicit_station_selection(tmp_path):
    root, prefix, _ = installation(tmp_path)
    actual = hook.station_environment(prefix, {})
    assert actual["ROS_DOMAIN_ID"] == "42"
    assert actual["MMC_STATION_ROOT"] == str(root)
    assert actual["PIPER_CONFIG_DIR"] == str(root / "third_party/piper_control/config")
    alternate = tmp_path / "other.json"
    alternate.write_text('{"ros_domain_id": 77}')
    assert (
        hook.station_environment(prefix, {"MMC_STATION_CONFIG": str(alternate)})["ROS_DOMAIN_ID"]
        == "77"
    )
    assert hook.station_environment(prefix, {"ROS_DOMAIN_ID": "191"})["ROS_DOMAIN_ID"] == "191"
    with pytest.raises(ValueError, match="external dependency override"):
        hook.station_environment(prefix, {"MMC_PIPER_CONTROL_PATH": str(tmp_path / "elsewhere")})


@pytest.mark.parametrize("value", [True, -1, 233, "bad", 1.5])
def test_invalid_station_domain_rejected_before_export(tmp_path, value):
    root, prefix, _ = installation(tmp_path)
    (root / "config/workstation.json").write_text(json.dumps({"ros_domain_id": value}))
    with pytest.raises(ValueError, match="ROS_DOMAIN_ID"):
        hook.station_environment(prefix, {})


def test_installation_without_source_uses_packaged_configuration(tmp_path):
    root, prefix, share = installation(tmp_path)
    (root / "config/dependencies.json").unlink()
    actual = hook.station_environment(prefix, {})
    assert actual["ROS_DOMAIN_ID"] == "93"
    assert actual["MMC_STATION_CONFIG"] == str(share / "config/workstation.json")
    assert actual["PIPER_CONFIG_DIR"] == str(share / "piper_config")
    assert "MMC_STATION_ROOT" not in actual
    assert "MMC_DEPENDENCIES_FILE" not in actual


def test_generated_exports_quote_paths_without_shell_execution(tmp_path):
    _, prefix, _ = installation(tmp_path)
    sentinel = tmp_path / "unexpected"
    selected = f"/config/$(touch {sentinel}) ' literal"
    env = dict(os.environ, PIPER_CONFIG_DIR=selected)
    env["PYTHONPATH"] = str(ROOT / "templates/station_reference/ros2/station_runtime")
    for key in ("MMC_STATION_ROOT", "MMC_STATION_CONFIG", "MMC_DEPENDENCIES_FILE"):
        env.pop(key, None)
    exports = subprocess.check_output(["python3", str(SCRIPT), str(prefix)], env=env, text=True)
    result = subprocess.check_output(
        ["bash", "-c", 'eval "$1"; printf "%s" "$PIPER_CONFIG_DIR"', "--", exports], text=True
    )
    assert result == selected
    assert not sentinel.exists()
    assert f"export PIPER_CONFIG_DIR={shlex.quote(selected)}" in exports
