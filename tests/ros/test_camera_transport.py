"""DDS image contract, source age and mode checks; no physical camera is opened."""

import json
import os
import time
import uuid

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image
from station_runtime.ros_image_source import RosImageSource
from std_msgs.msg import String

pytestmark = pytest.mark.ros


def test_ros_image_source_rejects_replayed_bad_and_wrong_mode_images():
    namespace = "/camera_test_" + uuid.uuid4().hex
    context = Context()
    rclpy.init(context=context)
    node = Node("fake_camera", context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(node)
    images = node.create_publisher(Image, namespace + "/image_raw", qos_profile_sensor_data)
    health = node.create_publisher(String, namespace + "/health", 1)
    source = RosImageSource(namespace + "/image_raw", namespace + "/health", mode="hardware")
    source.start()

    def publish(*, age=0, mode="hardware", malformed=False):
        stamp = time.time() - age
        message = Image()
        message.header.stamp.sec = int(stamp)
        message.header.stamp.nanosec = int((stamp % 1) * 1e9)
        message.header.frame_id = "test_optical"
        message.height, message.width, message.step = 2, 3, 12
        message.encoding = "bgr8"
        message.data = bytes(range(24)) if not malformed else b"broken"
        images.publish(message)
        health.publish(
            String(data=json.dumps({"ready": True, "mode": mode, "received_unix": stamp}))
        )
        executor.spin_once(timeout_sec=0.03)

    try:
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            publish()
            try:
                frame = source.read(timeout_s=0.1, max_age_s=0.5)
                break
            except TimeoutError:
                pass
        else:
            raise AssertionError("DDS camera image not received")
        assert frame.image.shape == (2, 3, 3)
        assert frame.image[1, 0].tolist() == [12, 13, 14]  # row padding is not image data
        first_sequence = frame.sequence
        time.sleep(0.55)
        publish(age=5)
        with pytest.raises(TimeoutError):
            source.read(timeout_s=0.1, max_age_s=0.5)
        publish(mode="sim")
        with pytest.raises(TimeoutError):
            source.read(timeout_s=0.1, max_age_s=0.5)
        publish(malformed=True)
        with pytest.raises(TimeoutError):
            source.read(timeout_s=0.1, max_age_s=0.5)
        publish()
        assert (
            source.read(after_sequence=first_sequence, timeout_s=1, max_age_s=0.5).sequence
            > first_sequence
        )
    finally:
        source.close()
        executor.remove_node(node)
        executor.shutdown()
        node.destroy_node()
        rclpy.shutdown(context=context)
