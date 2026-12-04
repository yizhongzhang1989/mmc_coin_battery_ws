"""Start the site's read-only task/status interface from the common device inventory."""

import argparse

from station_runtime.config import StationConfig
from station_runtime.deployment import load_deployment

from .application import create_runtime


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from station_runtime.ros_node import StationObservationNode

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    deployment = load_deployment(args.config)
    config = StationConfig.from_dict(
        {
            "schema_version": 1,
            "station_id": deployment["station_id"],
            "mode": "ros_observe",
            "feedback_timeout_s": deployment["freshness_s"],
            "robots": [
                {"robot_id": r["id"], "namespace": r["namespace"]} for r in deployment["robots"]
            ],
        }
    )
    rclpy.init()
    node = StationObservationNode(
        create_runtime(config), discovery_mode=args.mode, config_file=args.config
    )
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
