"""Declare existing ROS topics without opening hardware or creating command producers."""

import argparse
import json
from pathlib import Path

from .deployment import load_deployment
from .devices import camera_descriptor, robot_descriptor
from .node_parameters import ParameterSpec, station_parameters
from .ros_devices import DeviceAnnouncer


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args

    parser = argparse.ArgumentParser(description=__doc__)
    source = parser.add_mutually_exclusive_group(required=True)
    source.add_argument("--descriptor", help="JSON device descriptor for existing ROS topics")
    source.add_argument("--config", help="station deployment containing an existing device")
    parser.add_argument("--id")
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    if args.config:
        config = load_deployment(args.config)
        robot = next((r for r in config["robots"] if r["id"] == args.id), None)
        sensor = next((s for s in config["sensors"] if s["id"] == args.id), None)
        if robot is None and sensor is None:
            parser.error("--id must select a configured device")
        descriptor = (
            robot_descriptor(config, robot, args.mode)
            if robot is not None
            else camera_descriptor(config, sensor, args.mode)
        )
    else:
        descriptor = json.loads(Path(args.descriptor).read_text())
        descriptor["mode"] = args.mode
    rclpy.init()
    node = rclpy.create_node("device_adapter_" + descriptor["id"])
    parameters = station_parameters(
        node,
        {"station_id": descriptor["station_id"]},
        args.mode,
        config_file=args.config,
        specs={
            "device_id": ParameterSpec(descriptor["id"], choices=(descriptor["id"],)),
            "discovery_ttl_s": ParameterSpec(2.0, minimum=0.5, maximum=30.0),
        },
    )
    announcer = None
    try:
        announcer = DeviceAnnouncer(node, descriptor, ttl_s=parameters["discovery_ttl_s"])
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if announcer:
            announcer.close()
        parameters.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
