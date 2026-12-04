"""Exercise real ROS launch/DDS sequencing using clearly marked local test sources."""

import json
import os
import signal
import socket
import subprocess
import sys
import time
import urllib.request
import uuid
from pathlib import Path

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

pytestmark = pytest.mark.ros
ROOT = Path(__file__).parents[2]


def unused_port():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return sock.getsockname()[1]


def deployment(tmp_path, *, failure=False):
    token = uuid.uuid4().hex
    config = json.loads((ROOT / "config/workstation.json").read_text())
    config.update(station_id="test_" + token, startup_timeout_s=8)
    config["dashboard"]["port"] = unused_port()
    config["sensors"] = [dict(config["sensors"][0], env_prefix="UNSET_" + token, env_files=[])]
    # HTTP ports are shared across DDS domains; isolate the camera's dashboard too.
    config["sensors"][0].setdefault("parameters", {})["server_port"] = unused_port()
    records = []
    for index, robot in enumerate(config["robots"]):
        record = tmp_path / f"robot-{index}.json"
        records.append(record)
        robot.update(
            module="fake_controller",
            dependency="fixture",
            namespace=f"/robot_{token}_{index}",
            python=sys.executable,
            ports={mode: unused_port() for mode in ["sim", "hardware"]},
        )
        robot.pop("setup_script", None)
        robot["env_files"] = []
        argv = [
            "--backend",
            "{backend}",
            "--namespace",
            "{namespace}",
            "--record",
            str(record),
            "--ros",
        ]
        robot["arguments"] = {"sim": argv, "hardware": argv}
    path = tmp_path / "deployment.json"
    path.write_text(json.dumps(config))
    manifest = tmp_path / "config/dependencies.json"
    manifest.parent.mkdir()
    manifest.write_text(
        json.dumps(
            {
                "dependencies": [
                    {
                        "name": "fixture",
                        "local_path": ".",
                        "submodule_path": ".",
                        "env": "UNSET_DEPENDENCY_" + token,
                    }
                ]
            }
        )
    )
    env = dict(
        os.environ,
        MMC_STATION_PYTHON=sys.executable,
        MMC_DEPENDENCIES_FILE=str(manifest),
        MMC_STATION_ROOT=str(tmp_path),
        PYTHONPATH=os.pathsep.join(
            [
                str(Path(__file__).parent / "fixtures"),
                str(ROOT / "templates/station_reference/ros2/station_runtime"),
                os.getenv("PYTHONPATH", ""),
            ]
        ),
    )
    code = """
import sys
from launch import LaunchDescription, LaunchService
from launch.actions import SetLaunchConfiguration
from station_runtime.launching import description
service = LaunchService(noninteractive=True)
service.include_launch_description(LaunchDescription([
    SetLaunchConfiguration('mode', sys.argv[2]),
    *description('all', sys.argv[1]).entities]))
sys.exit(service.run())
"""
    log = tmp_path / "launch.log"
    stream = log.open("w")
    process = subprocess.Popen(
        [sys.executable, "-u", "-c", code, str(path), "hardware" if failure else "sim"],
        env=env,
        stdout=stream,
        stderr=subprocess.STDOUT,
        start_new_session=True,
    )
    stream.close()
    return process, log, config, records


def stop_owned_launch(process):
    if process.poll() is None:
        process.send_signal(signal.SIGINT)
        process.wait(timeout=15)


def test_full_launch_waits_for_images_and_exposes_ros_stop(tmp_path):
    process, log, config, records = deployment(tmp_path)
    url = f"http://127.0.0.1:{config['dashboard']['port']}"
    try:
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            assert process.poll() is None, log.read_text()
            if "STATION READY" in log.read_text():
                break
            time.sleep(0.05)
        else:
            raise AssertionError(log.read_text())
        text = log.read_text()
        assert text.index('"stage": "dashboard", "state": "ready"') < text.index("STAGE sensors")
        assert text.index('"stage": "sensors", "state": "ready"') < text.index("STAGE robots")
        assert all(json.loads(p.read_text())["enabled"] is False for p in records)
        with urllib.request.urlopen(url + "/api/state", timeout=3) as response:
            state = json.load(response)
        assert state["mode"] == "sim" and all(c["ready"] for c in state["components"].values())
        request = urllib.request.Request(
            url + "/api/self_check",
            data=b"{}",
            headers={"Content-Type": "application/json", "Origin": url},
        )
        with urllib.request.urlopen(request, timeout=5) as response:
            result = json.load(response)
        assert result["success"] and json.loads(result["message"])["code"] == "OK"
        request = urllib.request.Request(
            url + "/api/stop/arm_piper",
            data=b"{}",
            headers={"Content-Type": "application/json", "Origin": url},
        )
        with urllib.request.urlopen(request, timeout=5) as response:
            assert json.load(response)["message"] == "test fixture stop acknowledged"
    finally:
        stop_owned_launch(process)
    assert process.returncode == 0, log.read_text()
    assert "escalating to" not in log.read_text(), log.read_text()
    assert "Traceback" not in log.read_text(), log.read_text()
    with pytest.raises(OSError):
        urllib.request.urlopen(url + "/api/state", timeout=0.3)


def test_sensor_startup_failure_never_starts_robots(tmp_path):
    process, log, _, records = deployment(tmp_path, failure=True)
    try:
        assert process.wait(timeout=15) != 0
        assert "STAGE sensors" in log.read_text()
        assert "STAGE robots" not in log.read_text()
        assert not any(p.exists() for p in records)
    finally:
        stop_owned_launch(process)


def test_readiness_timeout_fails_without_starting_devices(tmp_path):
    config = json.loads((ROOT / "config/workstation.json").read_text())
    config.update(station_id="missing_" + uuid.uuid4().hex, startup_timeout_s=0.3)
    path = tmp_path / "missing.json"
    path.write_text(json.dumps(config))
    result = subprocess.run(
        [
            sys.executable,
            "-m",
            "station_runtime.ros_readiness",
            "--config",
            str(path),
            "--mode",
            "sim",
            "--stage",
            "dashboard",
        ],
        capture_output=True,
        text=True,
        timeout=5,
    )
    assert result.returncode == 2
    assert '"state": "failed"' in result.stdout
