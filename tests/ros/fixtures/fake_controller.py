"""DDS-only launch fixture: no SDK, hardware transport, enable or motion implementation."""

import argparse
import json
from pathlib import Path

import rclpy
from rclpy.node import Node
from std_msgs.msg import String
from std_srvs.srv import Trigger


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--backend", required=True)
    parser.add_argument("--namespace", "--ros-namespace", required=True)
    parser.add_argument("--record", required=True)
    parser.add_argument("--ros", action="store_true", required=True)
    args = parser.parse_args()
    Path(args.record).write_text(json.dumps({"started": True, "enabled": False}))
    rclpy.init()
    node = Node("fake_controller", namespace=args.namespace)
    publisher = node.create_publisher(String, "state", 1)
    state = {
        "connected": True,
        "enabled": False,
        "mode": "disabled",
        "errors": [],
        "feedback_age": 0.0,
        "joint_names": ["test_joint"],
        "positions": [0.0],
        "velocities": [0.0],
        "efforts": [0.0],
    }
    node.create_timer(0.05, lambda: publisher.publish(String(data=json.dumps(state))))

    def stop(request, response):
        response.success, response.message = True, "test fixture stop acknowledged"
        return response

    node.create_service(Trigger, "stop", stop)
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
