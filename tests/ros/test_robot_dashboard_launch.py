"""Combined and independent dashboard launch, using actual controller simulators."""

import json
import os
import re
import signal
import socket
import subprocess
import time
import urllib.request
import uuid
from pathlib import Path

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

from robot_application_toolkit.ros_state import RosRobotClient

ROOT = Path(__file__).resolve().parents[2]
pytestmark = pytest.mark.ros


@pytest.mark.parametrize("model", ["piper", "nero"])
@pytest.mark.parametrize("dashboard_mode", ["omitted", "running", "occupied"])
def test_robot_launch_keeps_controller_alive_when_dashboard_exits(tmp_path, model, dashboard_mode):
    occupied = dashboard_mode == "occupied"
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    config = json.loads((ROOT / "config/workstation.json").read_text())
    config["station_id"] = "client_launch_" + uuid.uuid4().hex
    config["services"] = {"robot_status_redis": {"enabled": False}}
    ports = set()

    def unused_port():
        while True:
            with socket.socket() as sock:
                sock.bind(("127.0.0.1", 0))
                number = sock.getsockname()[1]
            if number not in ports:
                ports.add(number)
                return number

    config["dashboard"]["port"] = unused_port()
    for entry in config["robots"]:
        if "ports" in entry:
            entry["ports"] = {"sim": unused_port(), "hardware": unused_port()}
        entry["namespace"] = f"/{config['station_id']}/{entry['id']}"
    robot = next(r for r in config["robots"] if r["id"] == "arm_" + model)
    dashboard_port = unused_port()
    path = tmp_path / "station.json"
    path.write_text(json.dumps(config))
    api = RosRobotClient(namespace=robot["namespace"])
    dashboard = f"http://127.0.0.1:{dashboard_port}"
    processes = []

    def launch(filename, *extra):
        log_path = tmp_path / f"launch-{len(processes)}.log"
        with log_path.open("w") as log:
            child = subprocess.Popen(
                [
                    "ros2",
                    "launch",
                    "mmc_coin_battery_station",
                    filename,
                    "mode:=sim",
                    "id:=" + robot["id"],
                    "config:=" + str(path),
                    *extra,
                ],
                cwd=tmp_path,
                env=dict(os.environ),
                stdin=subprocess.DEVNULL,
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        processes.append(child)
        return child, log_path

    def wait(check, log_path):
        deadline = time.monotonic() + 15
        while time.monotonic() < deadline:
            try:
                result = check()
                if result:
                    return result
            except (OSError, RuntimeError):
                pass
            time.sleep(0.05)
        pytest.fail(log_path.read_text())

    def get(base):
        if isinstance(base, RosRobotClient):
            return base.state()
        with urllib.request.urlopen(base + "/api/state", timeout=1) as response:
            return json.load(response)

    blocker = socket.socket()
    try:
        if occupied:
            blocker.bind(("127.0.0.1", dashboard_port))
            blocker.listen()
        extra = [] if dashboard_mode == "omitted" else [f"dashboard_port:={dashboard_port}"]
        combined, log_path = launch("robot.launch.py", *extra)
        assert wait(lambda: get(api), log_path)["enabled"] is False
        if dashboard_mode == "omitted":
            assert robot["id"] + "_dashboard-" not in log_path.read_text()
            # The independent UI entry point also does nothing without a port.
            empty, empty_log = launch("robot_dashboard.launch.py")
            assert empty.wait(timeout=10) == 0, empty_log.read_text()
            assert "process started with pid" not in empty_log.read_text()
        elif occupied:
            wait(lambda: "address already in use" in log_path.read_text(), log_path)
        else:
            assert wait(lambda: get(dashboard), log_path)["enabled"] is False
            with urllib.request.urlopen(dashboard, timeout=1) as response:
                assert b"<html" in response.read().lower()
            pattern = rf"\[{robot['id']}_dashboard-\d+\]: process started with pid \[(\d+)\]"
            match = re.search(pattern, log_path.read_text())
            assert match, log_path.read_text()
            os.kill(int(match[1]), signal.SIGINT)
            wait(lambda: "process has finished cleanly" in log_path.read_text(), log_path)
        assert combined.poll() is None
        assert get(api)["enabled"] is False
        with RosRobotClient(namespace=robot["namespace"]) as client:
            assert client.info()["joint_names"] == get(api)["joint_names"]
        if occupied:
            blocker.close()
        # A new dashboard launch attaches to the same controller, without restarting it.
        separate, separate_log = launch(
            "robot_dashboard.launch.py", f"dashboard_port:={dashboard_port}"
        )
        assert wait(lambda: get(dashboard), separate_log)["enabled"] is False
        # Terminal Ctrl+C signals the launch's foreground process group.
        os.killpg(separate.pid, signal.SIGINT)
        separate.wait(timeout=10)
        assert combined.poll() is None and get(api)["connected"]
    finally:
        api.close()
        blocker.close()
        for process in reversed(processes):
            if process.poll() is None:
                os.killpg(process.pid, signal.SIGINT)
                try:
                    process.wait(timeout=12)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait(timeout=3)
