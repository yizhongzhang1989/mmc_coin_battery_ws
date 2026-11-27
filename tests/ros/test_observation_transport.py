"""Real DDS messages with a fake producer; never connects to controller processes."""

import json
import os
import time
import uuid

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("set MMC_TEST_ROS=1 in an isolated ROS environment", allow_module_level=True)

import rclpy
from mmc_coin_battery_station.application import create_runtime
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from station_runtime.config import StationConfig
from station_runtime.observations import mock_state
from station_runtime.ros_node import StationObservationNode
from std_msgs.msg import String
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros


def test_ros_feedback_service_and_status():
    suffix = uuid.uuid4().hex
    namespace = "/test_robot_" + suffix
    station_id = "test_station_" + suffix
    config = StationConfig.from_dict(
        {
            "schema_version": 1,
            "station_id": station_id,
            "mode": "ros_observe",
            "feedback_timeout_s": 0.5,
            "robots": [{"robot_id": "arm", "namespace": namespace}],
        }
    )
    context = Context()
    rclpy.init(context=context)
    station = StationObservationNode(create_runtime(config), context=context)
    producer = Node("test_producer_" + suffix, context=context)
    executor = SingleThreadedExecutor(context=context)
    executor.add_node(station)
    executor.add_node(producer)
    publisher = producer.create_publisher(String, namespace + "/state", 1)
    statuses = []
    producer.create_subscription(
        String, "/" + station_id + "/status", lambda m: statuses.append(json.loads(m.data)), 1
    )
    client = producer.create_client(Trigger, "/" + station_id + "/self_check")

    def until(predicate, publish=None, timeout=5):
        deadline = time.monotonic() + timeout
        while time.monotonic() < deadline:
            if publish is not None:
                publisher.publish(String(data=publish))
            executor.spin_once(timeout_sec=0.02)
            if predicate():
                return
        raise AssertionError("DDS condition timed out")

    try:
        until(lambda: client.service_is_ready() and publisher.get_subscription_count() == 1)
        future = client.call_async(Trigger.Request())
        until(future.done)
        assert not future.result().success
        until(lambda: station.runtime.status()["diagnostics_ok"], json.dumps(mock_state()))
        future = client.call_async(Trigger.Request())
        until(future.done, json.dumps(mock_state()))
        assert future.result().success
        assert json.loads(future.result().message)["mode"] == "ros_observe"
        until(lambda: any(s["diagnostics_ok"] for s in statuses), json.dumps(mock_state()))
        until(lambda: not station.runtime.status()["diagnostics_ok"], "not JSON")
        assert station.runtime.status()["robots"]["arm"]["reason"] == "INVALID_FEEDBACK"
        until(lambda: station.runtime.status()["diagnostics_ok"], json.dumps(mock_state()))
        until(lambda: station.runtime.status()["robots"]["arm"]["reason"] == "STALE_FEEDBACK")
        assert all(s["motion_enabled"] is False for s in statuses)
    finally:
        executor.remove_node(station)
        executor.remove_node(producer)
        station.destroy_node()
        producer.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)
