"""Full native simulation bringup and hot-plug devices; no physical devices are started."""

import copy
import json
import os
import signal
import socket
import subprocess
import threading
import time
import urllib.request
import uuid
from contextlib import ExitStack
from pathlib import Path

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from robot_application_toolkit.ros_state import RosRobotClient
from sensor_msgs.msg import Temperature
from station_runtime.devices import topic_endpoint
from station_runtime.ros_devices import DeviceAnnouncer

pytestmark = pytest.mark.ros
ROOT = Path(__file__).parents[2]


def test_native_bringup_and_late_camera_sensor_robot(tmp_path):
    config = json.loads(
        (ROOT / "ros2/mmc_coin_battery_station/config/workstation.json").read_text()
    )
    camera_count = len(config["sensors"])
    robot_count = len(config["robots"])
    config.update(station_id="native_" + uuid.uuid4().hex, startup_timeout_s=20)
    config["services"] = {"robot_status_redis": {"enabled": False}}
    used_ports = set()

    def port():
        while True:
            with socket.socket() as sock:
                sock.bind(("127.0.0.1", 0))
                value = sock.getsockname()[1]
            if value not in used_ports:
                used_ports.add(value)
                return value

    config["dashboard"]["port"] = port()
    for sensor in config["sensors"]:
        sensor.setdefault("parameters", {})["server_port"] = port()
    for robot in config["robots"]:
        robot["namespace"] = "/" + config["station_id"] + "/" + robot["id"]
        robot["ports"] = {"sim": port(), "hardware": port()}
    base_config = tmp_path / "base.json"
    base_config.write_text(json.dumps(config))
    extra_config = copy.deepcopy(config)
    extra_robot = copy.deepcopy(config["robots"][1])
    extra_robot.update(
        id="added_piper",
        namespace="/" + config["station_id"] + "/added_piper",
        ports={"sim": port(), "hardware": port()},
    )
    extra_config["robots"].append(extra_robot)
    extra_camera = dict(
        config["sensors"][0],
        id="added_camera",
        frame_id="added_camera_optical",
        parameters={**config["sensors"][0].get("parameters", {}), "server_port": port()},
    )
    extra_config["sensors"].append(extra_camera)
    extras_path = tmp_path / "extras.json"
    extras_path.write_text(json.dumps(extra_config))
    processes = []

    def launch(entry, path, *extra):
        log_path = tmp_path / (entry + ".log")
        with log_path.open("w") as log:
            process = subprocess.Popen(
                [
                    "/usr/bin/python3",
                    "/opt/ros/humble/bin/ros2",
                    "launch",
                    "mmc_coin_battery_station",
                    entry + ".launch.py",
                    "mode:=sim",
                    "config:=" + str(path),
                    "workspace:=" + str(ROOT),
                    "dependencies:=" + str(ROOT / "config/dependencies.json"),
                    "python:=" + str(ROOT / ".venv-vision/bin/python"),
                    *extra,
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                start_new_session=True,
            )
        processes.append((process, log_path))
        return process, log_path

    def until(predicate, timeout=25):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            for process, log in processes:
                assert process.poll() is None, log.read_text()
            if predicate():
                return
            time.sleep(0.03)
        raise AssertionError(
            "native bringup condition timed out\n" + "\n".join(p.read_text() for _, p in processes)
        )

    url = f"http://127.0.0.1:{config['dashboard']['port']}"

    def dashboard():
        with urllib.request.urlopen(url + "/api/state", timeout=3) as response:
            return json.load(response)

    context = Context()
    rclpy.init(context=context)
    node = Node("late_sensor", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    thread = threading.Thread(target=executor.spin, daemon=True)
    thread.start()
    announce = None
    try:
        _, base_log = launch("bringup", base_config)
        until(lambda: "STATION READY" in base_log.read_text())
        text = base_log.read_text()
        assert text.index('"stage": "dashboard", "state": "ready"') < text.index("STAGE sensors")
        assert text.index('"stage": "sensors", "state": "ready"') < text.index("STAGE robots")
        with ExitStack() as stack:
            clients = [
                stack.enter_context(RosRobotClient(namespace=r["namespace"]))
                for r in config["robots"]
            ]
            for client in clients:
                assert client.query_state()["backend"] == "simulation"
                assert client.query_state()["enabled"] is False
            until(lambda: len(dashboard()["devices"]) == camera_count + robot_count)
            assert all(value["ready"] for value in dashboard()["components"].values())
            page = browser = None
            page_errors = []
            if os.environ.get("MMC_TEST_BROWSER") == "1":
                from playwright.sync_api import sync_playwright

                playwright = stack.enter_context(sync_playwright())
                browser = playwright.chromium.launch(
                    headless=True,
                    args=[
                        "--use-gl=angle",
                        "--use-angle=swiftshader",
                        "--enable-unsafe-swiftshader",
                    ],
                )
                stack.callback(browser.close)
                page = browser.new_page(viewport={"width": 1440, "height": 1100})
                page.on("pageerror", lambda error: page_errors.append(str(error)))
                page.goto(url + "/devices")
                page.wait_for_function(
                    f"document.querySelectorAll('#cameras img').length==={camera_count} && [...document.querySelectorAll('#cameras img')].every(i=>i.naturalWidth>0)"
                )
                assert page.locator("#robots article").count() == robot_count

            # The running dashboard/application remain untouched while other launches join DDS.
            launch("camera", extras_path, "id:=added_camera")
            launch("robot", extras_path, "id:=added_piper")
            temperature = node.create_publisher(
                Temperature, "/" + config["station_id"] + "/temperature", qos_profile_sensor_data
            )
            announce = DeviceAnnouncer(
                node,
                dict(
                    station_id=config["station_id"],
                    id="ambient",
                    kind="sensor",
                    mode="sim",
                    topics={
                        "temperature": topic_endpoint(
                            "/" + config["station_id"] + "/temperature",
                            "sensor_msgs/msg/Temperature",
                        )
                    },
                ),
            )

            def publish_temperature():
                msg = Temperature(temperature=22.0)
                msg.header.stamp = node.get_clock().now().to_msg()
                temperature.publish(msg)

            node.create_timer(0.05, publish_temperature)
            until(
                lambda: all(
                    dashboard()["components"].get(key, {}).get("ready")
                    for key in ("added_camera", "added_piper", "ambient")
                )
            )
            state = dashboard()
            new_client = stack.enter_context(
                RosRobotClient.from_device(
                    state["devices"]["added_piper"]["descriptor"], mode="sim"
                )
            )
            assert new_client.query_state()["enabled"] is False
            if page:
                page.wait_for_function(
                    f"document.querySelectorAll('#cameras img').length==={camera_count + 1} && [...document.querySelectorAll('#cameras img')].every(i=>i.naturalWidth>0) && document.querySelectorAll('#robots article').length==={robot_count + 1} && document.querySelectorAll('#otherSensors article').length===1"
                )
                page.wait_for_function(
                    "document.getElementById('status-added_piper').textContent==='已连接'"
                )
                page.locator("#robots article").filter(has_text="added_piper").get_by_role(
                    "button"
                ).click()
                page.wait_for_function(
                    "document.getElementById('message').textContent==='保持请求已确认'"
                )
                page.wait_for_function(
                    "document.getElementById('status-added_piper').textContent==='已连接'"
                )
                assert page.evaluate("document.documentElement.scrollWidth <= window.innerWidth")
                page.screenshot(path=str(tmp_path / "native-dashboard.png"), full_page=True)
                assert not page_errors
                # The calibration workspace consumes the same live device directory.
                page.goto(url + "/calibration")
                page.wait_for_function(
                    f"window.calibrationConsoleState?.robots==={robot_count + 1} && window.calibrationConsoleState?.cameras==={camera_count + 1}"
                )
                page.select_option("#robot", "added_piper")
                page.select_option("#camera", "added_camera")
                page.fill("#session-name", "隔离仿真新增设备")
                page.click("#create-session")
                page.wait_for_function("Boolean(window.calibrationConsoleState?.session)")
                try:
                    page.wait_for_function("window.calibrationSceneModels?.includes('added_piper')")
                    page.wait_for_function(
                        "window.calibrationSceneState?.robots.includes('added_piper') && document.getElementById('board-image').naturalWidth>0"
                    )
                except Exception:
                    page.screenshot(path=str(tmp_path / "calibration-failed.png"), full_page=True)
                    raise AssertionError(
                        str(page_errors) + " " + page.locator("#scene-status").inner_text()
                    )
                assert page.locator("#selected-session").inner_text().find("added_piper") >= 0
                assert not page_errors
                page.screenshot(path=str(tmp_path / "calibration-console.png"), full_page=True)
                if os.environ.get("MMC_TEST_CALIBRATION") == "1":
                    import importlib.util

                    spec = importlib.util.spec_from_file_location(
                        "console_browser_fixture",
                        Path(__file__).parent / "fixtures/console_browser.py",
                    )
                    fixture = importlib.util.module_from_spec(spec)
                    spec.loader.exec_module(fixture)
                    fixture.exercise(page, node, config, tmp_path, new_client)
                    assert not page_errors
            else:
                request = urllib.request.Request(
                    url + "/api/stop/added_piper",
                    data=b"{}",
                    headers={"Content-Type": "application/json", "Origin": url},
                )
                with urllib.request.urlopen(request, timeout=5) as response:
                    assert json.load(response)["success"]
            assert new_client.query_state()["enabled"] is False
            # Removing the owner must invalidate the newly discovered device without restarting consumers.
            announce.close()
            announce = None
            until(lambda: dashboard()["devices"]["ambient"]["status"] == "offline", timeout=5)
            (tmp_path / "verified.json").write_text(
                json.dumps(
                    {
                        "mode": "sim",
                        "initial_devices": camera_count + robot_count,
                        "late_devices": 3,
                        "browser_verified": page is not None,
                        "robots_disabled_at_exit": True,
                        "simulation_teaching_exercised": os.environ.get("MMC_TEST_CALIBRATION")
                        == "1",
                    }
                )
            )
    finally:
        if announce:
            announce.close()
        executor.shutdown()
        thread.join(timeout=3)
        node.destroy_node()
        rclpy.shutdown(context=context)
        for process, _ in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                process.wait(timeout=20)
        for process, log in processes:
            assert process.returncode == 0, log.read_text()
            assert "Traceback (most recent call last):" not in log.read_text(), log.read_text()
            assert "process has died" not in log.read_text(), log.read_text()
            assert "escalating to" not in log.read_text(), log.read_text()
