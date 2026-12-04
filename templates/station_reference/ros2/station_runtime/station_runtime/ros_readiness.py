"""ROS readiness gate used by launch; timeout never authorizes the next stage."""

import argparse
import json
import time

from .deployment import health_topic, load_deployment
from .node_parameters import ParameterSpec, station_parameters
from .readiness import Readiness


def subscribe(node, config, tracker):
    from std_msgs.msg import String

    subscriptions = []

    def receive(component, text, robot):
        try:
            value = json.loads(text)
        except (ValueError, TypeError):
            value = None
        tracker.receive(component, value, robot=robot)

    for component in ["status_store", "dashboard", *(s["id"] for s in config["sensors"])]:
        subscriptions.append(
            node.create_subscription(
                String,
                health_topic(config, component),
                lambda m, key=component: receive(key, m.data, False),
                1,
            )
        )
    for robot in config["robots"]:
        subscriptions.append(
            node.create_subscription(
                String,
                robot["namespace"] + "/state",
                lambda m, key=robot["id"]: receive(key, m.data, True),
                1,
            )
        )
    return subscriptions


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.utilities import remove_ros_args
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    parser.add_argument(
        "--stage", choices=["infrastructure", "dashboard", "sensors", "robots"], required=True
    )
    args = parser.parse_args(remove_ros_args()[1:])
    config = load_deployment(args.config)
    rclpy.init()
    node = Node("wait_for_" + args.stage, namespace="/" + config["station_id"])
    parameters = station_parameters(
        node,
        config,
        args.mode,
        config_file=args.config,
        specs={
            "stage": ParameterSpec(args.stage, choices=(args.stage,)),
            "startup_timeout_s": ParameterSpec(float(config["startup_timeout_s"]), minimum=0.1),
            "freshness_s": ParameterSpec(float(config["freshness_s"]), minimum=0.01),
        },
    )
    config["startup_timeout_s"], config["freshness_s"] = (
        parameters["startup_timeout_s"],
        parameters["freshness_s"],
    )
    tracker = Readiness(config, args.mode)
    subscriptions = subscribe(node, config, tracker)
    publisher = node.create_publisher(String, "bringup/status", 1)
    deadline = time.monotonic() + config["startup_timeout_s"]
    code = 2
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.1)
            ready = tracker.ready(args.stage)
            expired = time.monotonic() >= deadline
            state = "ready" if ready else "failed" if expired else "waiting"
            payload = {
                "stage": args.stage,
                "state": state,
                "mode": args.mode,
                "components": tracker.report(args.stage),
                "received_unix": time.time(),
            }
            publisher.publish(String(data=json.dumps(payload)))
            if ready or expired:
                print(json.dumps(payload), flush=True)
                code = 0 if ready else 2
                break
    except KeyboardInterrupt:
        code = 130
    finally:
        del subscriptions
        parameters.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
    raise SystemExit(code)


if __name__ == "__main__":
    main()
