"""Installed SpaceMouse web assets and real DDS input, without a USB device."""

import json
import os
import signal
import socket
import subprocess
import time
import urllib.request

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

pytestmark = pytest.mark.ros


def test_spacemouse_dashboard_launch_receives_joy(tmp_path):
    import rclpy
    from rclpy.context import Context
    from rclpy.node import Node
    from sensor_msgs.msg import Joy

    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    assert os.environ["ROS_LOCALHOST_ONLY"] == "1"
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    log_path = tmp_path / "spacemouse.log"
    with log_path.open("w") as log:
        process = subprocess.Popen(
            ["ros2", "launch", "spacemouse", "dashboard.launch.py", f"http_port:={port}"],
            cwd=tmp_path,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
    context = Context()
    rclpy.init(context=context)
    node = Node("spacemouse_install_test", context=context)
    publisher = node.create_publisher(Joy, "/spacenav/joy", 1)
    message = Joy(axes=[0.1, -0.2, 0.3, -0.4, 0.5, -0.6], buttons=[1, 0])
    base = f"http://127.0.0.1:{port}"
    try:
        deadline = time.monotonic() + 10
        while time.monotonic() < deadline:
            assert process.poll() is None, log_path.read_text()
            message.header.stamp = node.get_clock().now().to_msg()
            publisher.publish(message)
            time.sleep(0.02)
            try:
                with urllib.request.urlopen(base + "/data", timeout=0.3) as response:
                    state = json.load(response)
                if state["joy"]["buttons"] == [1, 0]:
                    break
            except OSError:
                pass
        else:
            pytest.fail("No ROS input in installed SpaceMouse dashboard\n" + log_path.read_text())
        assert state["joy"]["axes"] == pytest.approx(message.axes)
        assert state["age"]["spacenav/joy"] < 0.5
        with urllib.request.urlopen(base, timeout=1) as response:
            assert response.status == 200 and b"SpaceMouse" in response.read()
    finally:
        node.destroy_node()
        context.shutdown()
        if process.poll() is None:
            os.killpg(process.pid, signal.SIGINT)
            try:
                process.wait(timeout=8)
            except subprocess.TimeoutExpired:
                os.killpg(process.pid, signal.SIGKILL)
                process.wait(timeout=3)
                pytest.fail("SpaceMouse launch did not shut down\n" + log_path.read_text())
    assert process.returncode == 0, log_path.read_text()
