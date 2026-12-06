"""Standalone reference contract: no site application, controller, or camera imports.

This file is also copied outside the repository and run against only the public
package wheels. Publishers below supply synthetic feedback on isolated DDS.
"""

import json
import os
import time
import uuid

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("set MMC_TEST_ROS=1 in an isolated ROS environment", allow_module_level=True)

import rclpy
from rclpy.context import Context
from rclpy.executors import SingleThreadedExecutor
from rclpy.node import Node
from station_runtime.config import StationConfig
from station_runtime.ros_node import StationObservationNode
from station_runtime.runtime import StationRuntime, TaskSpec
from std_msgs.msg import String
from std_srvs.srv import Trigger

pytestmark = pytest.mark.ros


def test_two_independent_station_applications(tmp_path, monkeypatch):
    # Do not inherit a deployed station's Redis connection or persistence choice.
    monkeypatch.setenv("ROBOT_PARAMETER_STORE", "none")
    monkeypatch.setenv("ROBOT_STATE_STORE", "none")
    suffix = uuid.uuid4().hex
    station_ids = ["inspection_" + suffix, "assembly_" + suffix]
    namespaces = ["/arm_a_" + suffix, "/arm_b_" + suffix, "/indexer_" + suffix]
    inventories = [
        [{"robot_id": "arm", "namespace": namespaces[0]}],
        [
            {"robot_id": "arm", "namespace": namespaces[1]},
            {"robot_id": "indexer", "namespace": namespaces[2]},
        ],
    ]
    configurations = []
    for station_id, robots in zip(station_ids, inventories):
        path = tmp_path / (station_id + ".json")
        path.write_text(
            json.dumps(
                {
                    "schema_version": 1,
                    "station_id": station_id,
                    "mode": "ros_observe",
                    "feedback_timeout_s": 0.8,
                    "robots": robots,
                }
            )
        )
        configurations.append(StationConfig.load(path))
    runtimes = [
        StationRuntime(
            config,
            (TaskSpec("self_check", True, "Read-only diagnosis"), TaskSpec(task, False, "Planned")),
        )
        for config, task in zip(configurations, ("inspect_product", "assemble_product"))
    ]
    context = Context()
    rclpy.init(context=context)
    executor = SingleThreadedExecutor(context=context)
    nodes = []
    try:
        for runtime in runtimes:
            nodes.append(StationObservationNode(runtime, context=context))
        producer = Node("reference_contract_" + suffix, context=context)
        nodes.append(producer)
        for node in nodes:
            executor.add_node(node)
        publishers = [producer.create_publisher(String, ns + "/state", 1) for ns in namespaces]
        received = {station_id: [] for station_id in station_ids}
        for station_id in station_ids:
            producer.create_subscription(
                String,
                "/" + station_id + "/status",
                lambda message, key=station_id: received[key].append(json.loads(message.data)),
                1,
            )
        clients = [
            producer.create_client(Trigger, "/" + station_id + "/self_check")
            for station_id in station_ids
        ]

        def until(predicate, messages=None, timeout=5):
            deadline = time.monotonic() + timeout
            while time.monotonic() < deadline:
                for publisher, payload in zip(publishers, messages or (None,) * 3):
                    if payload is not None:
                        publisher.publish(String(data=payload))
                executor.spin_once(timeout_sec=0.01)
                if predicate():
                    return
            raise AssertionError("isolated reference DDS condition timed out")

        def feedback(joints, **changes):
            return json.dumps(
                {
                    "connected": True,
                    "errors": [],
                    "feedback_age": 0.0,
                    "joint_names": ["axis_" + str(i) for i in range(joints)],
                    "positions": [0.1] * joints,
                    "velocities": [0.0] * joints,
                    "efforts": [0.0] * joints,
                    **changes,
                }
            )

        def check(index, expected, messages=None):
            future = clients[index].call_async(Trigger.Request())
            until(future.done, messages)
            response = future.result()
            assert response.success is expected
            result = json.loads(response.message)
            assert result["station_id"] == station_ids[index]
            assert set(result["details"]) == {r["robot_id"] for r in inventories[index]}

        until(lambda: all(client.service_is_ready() for client in clients))
        until(lambda: all(pub.get_subscription_count() == 1 for pub in publishers))
        for index, runtime in enumerate(runtimes):
            assert all(r["reason"] == "NO_FEEDBACK" for r in runtime.status()["robots"].values())
            check(index, False)

        valid = [feedback(4), feedback(7), feedback(2)]
        until(lambda: runtimes[0].status()["diagnostics_ok"], [valid[0], None, None])
        check(0, True, [valid[0], None, None])
        check(1, False, [valid[0], None, None])
        assert all(r["reason"] == "NO_FEEDBACK" for r in runtimes[1].status()["robots"].values())
        until(lambda: all(r.status()["diagnostics_ok"] for r in runtimes), valid)
        for index in range(2):
            check(index, True, valid)

        # A bad, stale, disconnected or faulted arm in B must leave A healthy.
        cases = [
            ("not JSON", "INVALID_FEEDBACK"),
            (feedback(7, positions=[0.1] * 6), "INVALID_FEEDBACK"),
            (feedback(7, connected=False), "DISCONNECTED"),
            (feedback(7, errors=["synthetic_controller_fault"]), "CONTROLLER_ERROR"),
            (feedback(7, feedback_age=1.0), "STALE_FEEDBACK"),
            (None, "STALE_FEEDBACK"),
        ]
        for invalid, reason in cases:
            until(lambda: all(r.status()["diagnostics_ok"] for r in runtimes), valid)
            messages = [valid[0], invalid, valid[2]]
            until(lambda: runtimes[1].status()["robots"]["arm"]["reason"] == reason, messages)
            check(0, True, messages)
            check(1, False, messages)
            assert runtimes[1].status()["robots"]["indexer"]["ok"]
            until(
                lambda: received[station_ids[1]]
                and received[station_ids[1]][-1]["robots"]["arm"]["reason"] == reason,
                messages,
            )
        until(lambda: all(r.status()["diagnostics_ok"] for r in runtimes), valid)
        for index in range(2):
            check(index, True, valid)

        # Application task catalogs and request-id caches are per runtime.
        for index, own_task in enumerate(("inspect_product", "assemble_product")):
            other_task = ("assemble_product", "inspect_product")[index]
            assert {t["name"] for t in runtimes[index].catalog()} == {"self_check", own_task}
            assert runtimes[index].execute(own_task, "same-id")["code"] == "NOT_IMPLEMENTED"
            assert runtimes[index].execute(other_task)["code"] == "UNKNOWN_TASK"
        for index, station_id in enumerate(station_ids):
            until(lambda: bool(received[station_id]), valid)
            assert all(s["station_id"] == station_id for s in received[station_id])
            assert all(s["motion_enabled"] is False for s in received[station_id])
            expected_robots = {r["robot_id"] for r in inventories[index]}
            assert all(set(s["robots"]) == expected_robots for s in received[station_id])
            node_namespace = "/" + station_id
            published = producer.get_publisher_names_and_types_by_node("station", node_namespace)
            assert {name for name, _ in published} == {
                "/rosout",
                "/parameter_events",
                node_namespace + "/status",
            }
            assert producer.get_client_names_and_types_by_node("station", node_namespace) == []
            subscribed = producer.get_subscriber_names_and_types_by_node("station", node_namespace)
            assert {name for name, _ in subscribed} == {
                r["namespace"] + "/state" for r in inventories[index]
            }
    finally:
        for node in reversed(nodes):
            executor.remove_node(node)
            node.destroy_node()
        executor.shutdown()
        rclpy.shutdown(context=context)
