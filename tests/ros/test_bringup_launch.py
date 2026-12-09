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


def deployment(tmp_path, *, failure=False, redis_port=None, dashboard_port=None):
    token = uuid.uuid4().hex
    config = json.loads((ROOT / "config/workstation.json").read_text())
    config.update(station_id="test_" + token, startup_timeout_s=8)
    config["services"] = {"robot_status_redis": {"enabled": redis_port is not None, "web_port": 0}}
    if redis_port is not None:
        config["shared"] = {"parameters": {"redis_port": redis_port}}
        config["services"]["robot_status_redis"].update(
            auto_save_file_path=str(tmp_path / "parameters.json"), save_interval_s=0.1
        )
    config["dashboard"]["port"] = dashboard_port or unused_port()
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
            "--ros-namespace",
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
        assert '"stage": "dashboard", "state": "ready"' not in text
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
        # Add an unrelated standard sensor after dashboard/application have started.
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import qos_profile_sensor_data
        from sensor_msgs.msg import Temperature
        from station_runtime.devices import topic_endpoint
        from station_runtime.ros_devices import DeviceAnnouncer
        from std_msgs.msg import String

        context = Context()
        rclpy.init(context=context)
        node = Node("late_temperature", context=context)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        topic = "/" + config["station_id"] + "/ambient_temperature"
        publisher = node.create_publisher(Temperature, topic, qos_profile_sensor_data)
        statuses = []
        node.create_subscription(
            String,
            "/" + config["station_id"] + "/status",
            lambda m: statuses.append(json.loads(m.data)),
            1,
        )
        announce = DeviceAnnouncer(
            node,
            dict(
                station_id=config["station_id"],
                id="ambient",
                kind="sensor",
                mode="sim",
                topics={"temperature": topic_endpoint(topic, "sensor_msgs/msg/Temperature")},
            ),
        )
        try:
            deadline = time.monotonic() + 5
            while time.monotonic() < deadline:
                message = Temperature(temperature=22.0)
                message.header.stamp = node.get_clock().now().to_msg()
                publisher.publish(message)
                executor.spin_once(timeout_sec=0.03)
                with urllib.request.urlopen(url + "/api/state", timeout=3) as response:
                    state = json.load(response)
                if state["components"].get("ambient", {}).get("ready") and any(
                    s.get("devices", {})
                    .get("ambient", {})
                    .get("topics", {})
                    .get("temperature", {})
                    .get("fresh")
                    for s in statuses
                ):
                    break
            else:
                raise AssertionError("existing dashboard and station did not consume new sensor")
            assert "ambient" in state["other_sensors"]
            assert all(s["motion_enabled"] is False for s in statuses)
        finally:
            announce.close()
            executor.shutdown()
            node.destroy_node()
            rclpy.shutdown(context=context)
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


def test_dashboard_startup_failure_does_not_stop_robot_controllers(tmp_path):
    with socket.socket() as occupied:
        occupied.bind(("127.0.0.1", 0))
        occupied.listen()
        process, log, _, records = deployment(tmp_path, dashboard_port=occupied.getsockname()[1])
        try:
            deadline = time.monotonic() + 15
            while "STATION READY" not in log.read_text():
                assert process.poll() is None, log.read_text()
                assert time.monotonic() < deadline, log.read_text()
                time.sleep(0.05)
            assert all(json.loads(p.read_text())["enabled"] is False for p in records)
            assert process.poll() is None
            text = log.read_text().lower()
            assert "already occupied" in text or "address already in use" in text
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


def test_direct_camera_and_redis_launch_share_live_state_and_persist_parameters(
    tmp_path, local_redis
):
    import rclpy
    from rcl_interfaces.msg import Parameter, ParameterValue
    from rcl_interfaces.srv import SetParametersAtomically
    from robot_status_redis import RedisBackend

    process, log, config, records = deployment(tmp_path, redis_port=local_redis)
    prefix = f"{config['station_id']}_sim_domain_{os.environ['ROS_DOMAIN_ID']}"
    store = RedisBackend(port=local_redis, key_prefix=prefix)
    probe = None
    try:
        deadline = time.monotonic() + 15
        while "STATION READY" not in log.read_text():
            assert process.poll() is None, log.read_text()
            assert time.monotonic() < deadline, log.read_text()
            time.sleep(0.05)
        text = log.read_text()
        assert text.index('"stage": "infrastructure", "state": "ready"') < text.index(
            "START dashboard client"
        )
        assert all(json.loads(p.read_text())["enabled"] is False for p in records)
        node_path = "/" + config["station_id"] + "/camera_wrist"
        deadline = time.monotonic() + 5
        while True:
            state = store.get_entry("feedback" + node_path, "state")
            if state and state["value"]["ready"]:
                break
            assert time.monotonic() < deadline
            time.sleep(0.05)
        assert not state["persistent"] and state["value"]["mode"] == "sim"
        rclpy.init()
        probe = rclpy.create_node("parameter_probe_" + uuid.uuid4().hex[:8])
        service = probe.create_client(
            SetParametersAtomically, node_path + "/set_parameters_atomically"
        )
        assert service.wait_for_service(timeout_sec=3)
        future = service.call_async(
            SetParametersAtomically.Request(
                parameters=[
                    Parameter(name="publish_hz", value=ParameterValue(type=3, double_value=7.0))
                ]
            )
        )
        rclpy.spin_until_future_complete(probe, future, timeout_sec=3)
        assert future.result().result.successful
        deadline = time.monotonic() + 5
        while True:
            saved = store.get_entry("parameters" + node_path, "values")
            if saved and saved["value"]["publish_hz"] == 7.0:
                break
            assert time.monotonic() < deadline
            time.sleep(0.05)
        assert saved["persistent"]
    finally:
        stop_owned_launch(process)
        if probe:
            probe.destroy_node()
            rclpy.shutdown()
        store.close()
    assert process.returncode == 0, log.read_text()
    persisted = json.loads((tmp_path / "parameters.json").read_text())
    assert any('"publish_hz":7.0' in raw for raw in persisted["entries"].values())
    assert all(json.loads(raw)["persistent"] for raw in persisted["entries"].values())
    assert all("feedback" not in key for key in persisted["entries"])
