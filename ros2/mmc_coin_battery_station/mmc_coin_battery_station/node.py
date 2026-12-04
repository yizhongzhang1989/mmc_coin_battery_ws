import argparse

from station_runtime.config import StationConfig

from .application import create_runtime


def main():
    import rclpy
    from rclpy.utilities import remove_ros_args
    from station_runtime.ros_node import StationObservationNode

    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--discovery-mode", choices=["sim", "hardware"], default="hardware")
    args = parser.parse_args(remove_ros_args()[1:])
    config = StationConfig.load(args.config)
    if config.mode != "ros_observe":
        parser.error("station-node requires ros_observe config")
    rclpy.init()
    node = None
    try:
        node = StationObservationNode(
            create_runtime(config), discovery_mode=args.discovery_mode, config_file=args.config
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        if node is not None:
            node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
