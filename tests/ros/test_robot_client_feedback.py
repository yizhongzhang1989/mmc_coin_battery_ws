import json
import os
import time
import uuid

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS test environment required", allow_module_level=True)

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from robot_application_toolkit.ros_state import RosRobotClient
from std_msgs.msg import String

pytestmark = pytest.mark.ros


def test_common_ros_client_uses_fresh_feedback_and_drops_invalid_state():
    namespace = "/feedback_" + uuid.uuid4().hex
    context = Context()
    rclpy.init(context=context)
    node = Node("fake_feedback", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    publisher = node.create_publisher(String, namespace + "/state", 1)
    client = RosRobotClient("http://127.0.0.1:1", namespace, timeout=0.1)
    try:
        deadline = time.monotonic() + 3
        while time.monotonic() < deadline:
            publisher.publish(String(data=json.dumps({"feedback_age": 0.01, "connected": True})))
            executor.spin_once(timeout_sec=0.02)
            try:
                state = client.state()
                break
            except RuntimeError:
                pass
        else:
            raise AssertionError("ROS feedback not received")
        assert state["feedback_age"] >= 0.01
        time.sleep(0.25)
        with pytest.raises(RuntimeError):
            client.state()
        publisher.publish(String(data="null"))
        executor.spin_once(timeout_sec=0.1)
        with pytest.raises(RuntimeError):
            client.state()
    finally:
        client.close()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
