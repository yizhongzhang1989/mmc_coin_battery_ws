"""Read-only ROS discovery for a running legacy controller. Never sends commands.

Use native ROS feedback where it exists. --publish-state explicitly adds a GET-only
relay for a controller without ROS feedback; it never advertises a control service.
"""

import argparse
import json
import time
from urllib.request import urlopen

from .deployment import load_deployment
from .devices import robot_descriptor
from .node_parameters import ParameterSpec, station_parameters
from .processes import ComponentLock
from .ros_devices import DeviceAnnouncer


def read_json(port, name):
    if name not in {"state", "info"}:
        raise ValueError("only read-only controller observations are supported")
    with urlopen(f"http://127.0.0.1:{port}/api/{name}", timeout=0.15) as response:
        value = json.load(response)
    if not isinstance(value, dict):
        raise ValueError("controller response must be an object")
    return value


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--id", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    parser.add_argument("--publish-state", action="store_true")
    args = parser.parse_args(remove_ros_args()[1:])
    config = load_deployment(args.config)
    robot = next(r for r in config["robots"] if r["id"] == args.id)
    if "ports" not in robot:
        raise ValueError("This robot uses native ROS feedback; no legacy HTTP endpoint configured")
    port = robot["ports"][args.mode]
    state, info = read_json(port, "state"), read_json(port, "info")
    backend = "sim" if state.get("backend") == "simulation" else state.get("backend")
    if backend != args.mode:
        raise ValueError("existing controller backend does not match the selected mode")
    descriptor = robot_descriptor(config, robot, args.mode)
    descriptor["topics"] = {"state": descriptor["topics"]["state"]}
    descriptor["services"] = {}
    descriptor["information"] = info
    descriptor["observation_source"] = (
        "legacy HTTP GET relay" if args.publish_state else "existing native ROS feedback"
    )
    rclpy.init()
    node = rclpy.create_node("legacy_feedback_" + args.id)
    parameters = station_parameters(
        node,
        config,
        args.mode,
        config_file=args.config,
        specs={
            "device_id": ParameterSpec(args.id, choices=(args.id,)),
            "publish_state": ParameterSpec(args.publish_state, choices=(args.publish_state,)),
            "publish_hz": ParameterSpec(20.0, minimum=1.0, maximum=100.0),
            "discovery_ttl_s": ParameterSpec(2.0, minimum=0.5, maximum=30.0),
        },
    )
    publisher = lock = announcement = None
    try:
        if args.publish_state:
            topic = descriptor["topics"]["state"]["name"]
            lock = ComponentLock("legacy-feedback:" + topic)
            deadline = time.monotonic() + 1.0
            while time.monotonic() < deadline:
                rclpy.spin_once(node, timeout_sec=0.1)
                if node.count_publishers(topic):
                    raise RuntimeError("state already has a publisher; relay refused")
            publisher = node.create_publisher(String, topic, 1)

            def publish():
                try:
                    observed = read_json(port, "state")
                    actual = (
                        "sim"
                        if observed.get("backend") == "simulation"
                        else observed.get("backend")
                    )
                    if actual != args.mode:
                        return
                    publisher.publish(String(data=json.dumps(observed, allow_nan=False)))
                except (OSError, ValueError):
                    # No synthetic state or replacement timestamp: consumers expire old data.
                    pass

            node.create_timer(1 / parameters["publish_hz"], publish)
        announcement = DeviceAnnouncer(node, descriptor, ttl_s=parameters["discovery_ttl_s"])
        print(
            json.dumps(
                {
                    "device": args.id,
                    "mode": args.mode,
                    "control": "unavailable",
                    "source": descriptor["observation_source"],
                }
            ),
            flush=True,
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        parameters.close()
        if announcement:
            announcement.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()
        if lock:
            lock.close()


if __name__ == "__main__":
    main()
