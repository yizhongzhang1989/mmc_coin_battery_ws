"""Dynamic DDS additions, retained declarations, data expiry and duplicate identity rejection."""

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
from sensor_msgs.msg import CompressedImage, Image, Temperature
from station_runtime.devices import topic_endpoint
from station_runtime.observations import mock_state
from station_runtime.ros_devices import DeviceAnnouncer, DeviceSubscriber
from std_msgs.msg import String
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros


def test_existing_consumer_discovers_new_sensor_robot_late_join_and_expiry():
    station = "devices_" + uuid.uuid4().hex
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    consumer = Node("existing_consumer", context=context)
    producer = Node("new_device", context=context)
    late = Node("late_consumer", context=context)
    for node in (consumer, producer, late):
        executor.add_node(node)
    received = []
    subscriber = DeviceSubscriber(
        consumer,
        station,
        "sim",
        on_message=lambda d, r, m: received.append((d["id"], r, type(m).__name__)),
    )
    announces = []
    late_subscriber = None
    stop_calls = []

    def spin_until(condition, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            executor.spin_once(timeout_sec=0.02)
            if condition():
                return
        raise AssertionError(subscriber.report())

    try:
        temperature_topic = "/" + station + "/temperature"
        temp = producer.create_publisher(Temperature, temperature_topic, qos_profile_sensor_data)
        declaration = dict(
            station_id=station,
            id="ambient",
            kind="sensor",
            mode="sim",
            topics={
                "temperature": topic_endpoint(
                    temperature_topic, "sensor_msgs/msg/Temperature", max_age_s=0.3
                )
            },
        )
        announces.append(DeviceAnnouncer(producer, declaration, ttl_s=1.5))
        spin_until(lambda: "ambient" in subscriber.report())
        assert not subscriber.report()["ambient"]["topics"].get("temperature", {}).get("fresh")

        def publish_temperature():
            msg = Temperature(temperature=22.0)
            msg.header.stamp = producer.get_clock().now().to_msg()
            temp.publish(msg)

        sensor_timer = producer.create_timer(0.03, publish_temperature)
        spin_until(lambda: ("ambient", "temperature", "Temperature") in received)
        spin_until(lambda: subscriber.report()["ambient"]["topics"]["temperature"]["fresh"])
        robot_topic = "/" + station + "/robot/state"
        state = producer.create_publisher(String, robot_topic, 1)
        robot_timer = producer.create_timer(
            0.03, lambda: state.publish(String(data=json.dumps(mock_state())))
        )
        producer.create_service(
            Trigger, "/" + station + "/robot/stop", lambda req, res: stop_calls.append(req) or res
        )
        announces.append(
            DeviceAnnouncer(
                producer,
                dict(
                    station_id=station,
                    id="new_arm",
                    kind="robot",
                    mode="sim",
                    topics={
                        "state": topic_endpoint(robot_topic, "std_msgs/msg/String", qos="reliable")
                    },
                    services={
                        "stop": {
                            "name": "/" + station + "/robot/stop",
                            "type": "std_srvs/srv/Trigger",
                        }
                    },
                ),
            )
        )
        spin_until(lambda: ("new_arm", "state", "String") in received)
        assert stop_calls == []  # discovery never issues commands

        # A late reader receives DDS retained descriptors even after heartbeats are stopped.
        for announce in announces:
            announce.timer.cancel()
            announce.publish()
        late_subscriber = DeviceSubscriber(late, station, "sim", subscribe_data=False)
        spin_until(lambda: len(late_subscriber.report()) == 2, timeout=1.2)
        assert late_subscriber.bindings == {}
        assert {s.topic_name for s in late.subscriptions} == {"/" + station + "/devices"}
        assert (
            late_subscriber.report()["ambient"]["topics"]["temperature"]["reason"]
            == "not_subscribed"
        )
        for announce in announces:
            announce.timer.reset()

        sensor_timer.cancel()
        spin_until(lambda: not subscriber.report()["ambient"]["topics"]["temperature"]["fresh"])
        assert subscriber.report()["ambient"]["status"] == "online"  # heartbeat != sensor data

        duplicate = DeviceAnnouncer(producer, declaration, ttl_s=1.5)
        announces.append(duplicate)
        spin_until(lambda: subscriber.report()["ambient"]["status"] == "conflict")
        spin_until(lambda: late_subscriber.report()["ambient"]["status"] == "conflict")
        spin_until(lambda: "ambient" not in subscriber.bindings)
        announces[0].close()
        announces[0] = None
        sensor_timer.reset()
        spin_until(lambda: subscriber.report()["ambient"]["status"] == "online")
        spin_until(
            lambda: subscriber.report()["ambient"]["topics"].get("temperature", {}).get("fresh")
        )
        duplicate.close()
        announces[-1] = None
        spin_until(lambda: subscriber.report()["ambient"]["status"] == "offline")
        spin_until(lambda: late_subscriber.report()["ambient"]["status"] == "offline")
        robot_timer.cancel()
    finally:
        for announce in announces:
            if announce:
                announce.close()
        subscriber.close()
        if late_subscriber:
            late_subscriber.close()
        executor.shutdown()
        for node in (consumer, producer, late):
            node.destroy_node()
        rclpy.shutdown(context=context)


def test_new_camera_bad_data_types_and_modes_are_isolated():
    station = "devices_" + uuid.uuid4().hex
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    consumer = Node("existing_reader", context=context)
    producer = Node("new_sensors", context=context)
    executor.add_node(consumer)
    executor.add_node(producer)
    delivered = []
    subscriber = DeviceSubscriber(
        consumer, station, "sim", on_message=lambda d, r, m: delivered.append((d["id"], r))
    )
    announcers = []

    def declare(device_id, kind, topics, mode="sim"):
        announcers.append(
            DeviceAnnouncer(
                producer,
                dict(station_id=station, id=device_id, kind=kind, mode=mode, topics=topics),
            )
        )

    def until(predicate, publish=None):
        deadline = time.monotonic() + 5
        while time.monotonic() < deadline:
            if publish:
                publish()
            executor.spin_once(timeout_sec=0.01)
            if predicate():
                return
        raise AssertionError(subscriber.report())

    def status(device, role):
        return subscriber.report().get(device, {}).get("topics", {}).get(role, {})

    prefix = "/" + station
    try:
        images = producer.create_publisher(Image, prefix + "/image", qos_profile_sensor_data)
        previews = producer.create_publisher(
            CompressedImage, prefix + "/preview", qos_profile_sensor_data
        )
        declare(
            "new_camera",
            "camera",
            {
                "image": topic_endpoint(prefix + "/image", "sensor_msgs/msg/Image", max_age_s=0.3),
                "preview": topic_endpoint(prefix + "/preview", "sensor_msgs/msg/CompressedImage"),
            },
        )
        declare(
            "uninstalled",
            "sensor",
            {"data": topic_endpoint(prefix + "/custom", "not_installed/msg/Measurement")},
        )
        wrong_type = producer.create_publisher(String, prefix + "/wrong", 1)
        declare(
            "mismatch",
            "sensor",
            {"data": topic_endpoint(prefix + "/wrong", "sensor_msgs/msg/Temperature")},
        )
        declare(
            "wrong_mode",
            "sensor",
            {"data": topic_endpoint(prefix + "/temperature", "sensor_msgs/msg/Temperature")},
            mode="hardware",
        )
        until(
            lambda: status("uninstalled", "data").get("reason", "").startswith("unsupported_type")
        )
        until(
            lambda: status("mismatch", "data").get("reason") == "topic_type_mismatch",
            lambda: wrong_type.publish(String(data="not temperature")),
        )
        assert "wrong_mode" not in subscriber.report()

        message = Image(height=2, width=3, encoding="bgr8", step=9, data=bytes(18))

        def image_message(*, malformed=False, age=0, fixed_stamp=False):
            if not fixed_stamp:
                stamp = time.time() - age
                message.header.stamp.sec = int(stamp)
                message.header.stamp.nanosec = int((stamp % 1) * 1e9)
            message.data = b"broken" if malformed else bytes(18)
            images.publish(message)

        until(lambda: status("new_camera", "image").get("fresh"), image_message)
        assert ("new_camera", "image") in delivered
        until(
            lambda: status("new_camera", "image").get("reason") == "invalid_image_layout",
            lambda: image_message(malformed=True),
        )
        until(lambda: status("new_camera", "image").get("fresh"), image_message)
        until(
            lambda: status("new_camera", "image").get("reason") == "non_increasing_timestamp",
            lambda: image_message(fixed_stamp=True),
        )
        until(
            lambda: subscriber.samples["new_camera"]["image"][1] >= 4, lambda: image_message(age=5)
        )
        assert not status("new_camera", "image")["fresh"]
        until(lambda: status("new_camera", "image").get("fresh"), image_message)
        empty = CompressedImage()
        empty.header.stamp = producer.get_clock().now().to_msg()
        until(
            lambda: status("new_camera", "preview").get("reason") == "empty_compressed_image",
            lambda: previews.publish(empty),
        )

        robot_pub = producer.create_publisher(String, prefix + "/robot/state", 1)
        declare(
            "new_robot",
            "robot",
            {
                "state": topic_endpoint(
                    prefix + "/robot/state", "std_msgs/msg/String", qos="reliable"
                )
            },
        )
        until(
            lambda: status("new_robot", "state").get("reason") == "invalid_robot_state",
            lambda: robot_pub.publish(String(data="not json")),
        )
        until(
            lambda: status("new_robot", "state").get("reason") == "controller_mode_mismatch",
            lambda: robot_pub.publish(
                String(data=json.dumps(dict(mock_state(), backend="hardware")))
            ),
        )
        until(
            lambda: status("new_robot", "state").get("fresh"),
            lambda: robot_pub.publish(
                String(data=json.dumps(dict(mock_state(), backend="simulation")))
            ),
        )
        assert not status("mismatch", "data")["fresh"]
        assert not status("uninstalled", "data")["fresh"]
    finally:
        for announcer in announcers:
            announcer.close()
        subscriber.close()
        executor.shutdown()
        consumer.destroy_node()
        producer.destroy_node()
        rclpy.shutdown(context=context)


def test_read_only_robot_client_preserves_fault_feedback_and_cannot_issue_commands():
    from robot_application_toolkit.console_control import fresh_state
    from robot_application_toolkit.ros_state import RosRobotClient

    context = Context()
    rclpy.init(context=context)
    node = Node("read_only_fixture", context=context)
    topic = "/read_only_" + uuid.uuid4().hex + "/state"
    publisher = node.create_publisher(String, topic, 1)
    client = RosRobotClient.from_device(
        dict(
            kind="robot",
            mode="sim",
            topics={"state": {"name": topic, "type": "std_msgs/msg/String"}},
            information={"name": "read only fixture"},
        ),
        mode="sim",
    )
    try:
        deadline = time.monotonic() + 4
        while True:
            value = mock_state()
            value.update(
                backend="simulation", mode="fault", errors=["hardware fault"], timestamp=time.time()
            )
            publisher.publish(String(data=json.dumps(value)))
            try:
                observed = fresh_state(client, "sim", require_healthy=False)
                break
            except RuntimeError:
                assert time.monotonic() < deadline
                time.sleep(0.02)
        assert observed["errors"] == ["hardware fault"]
        assert client.info()["name"] == "read only fixture"
        assert client.read_only
        for command in [client.enable, client.stop, lambda: client.acquire_control("observer")]:
            with pytest.raises(RuntimeError, match="read-only"):
                command()
        assert client._service is None
    finally:
        client.close()
        node.destroy_node()
        rclpy.shutdown(context=context)
