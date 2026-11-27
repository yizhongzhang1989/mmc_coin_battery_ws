"""ROS 2 observation adapter; no command publishers or motion clients."""

import json

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .runtime import StationRuntime


class StationObservationNode(Node):
    def __init__(self, runtime: StationRuntime, **kwargs):
        super().__init__("station", namespace="/" + runtime.config.station_id, **kwargs)
        if runtime.config.mode != "ros_observe":
            self.destroy_node()
            raise ValueError("ROS observation node requires ros_observe mode")
        self.runtime = runtime
        qos = QoSProfile(depth=1, reliability=ReliabilityPolicy.RELIABLE)
        self.state_subscriptions = [
            self.create_subscription(
                String,
                robot.namespace + "/state",
                lambda message, robot_id=robot.robot_id: self._receive(robot_id, message),
                qos,
            )
            for robot in runtime.config.robots
        ]
        self.status_publisher = self.create_publisher(String, "status", qos)
        self.check_service = self.create_service(Trigger, "self_check", self._check)
        self.status_timer = self.create_timer(0.2, self._publish)

    def _receive(self, robot_id, message):
        try:
            state = json.loads(message.data)
        except (ValueError, TypeError):
            state = None
        self.runtime.observations.receive(robot_id, state)

    def _publish(self):
        self.status_publisher.publish(
            String(data=json.dumps(self.runtime.status(), allow_nan=False))
        )

    def _check(self, request, response):
        result = self.runtime.execute("self_check")
        response.success = result["state"] == "succeeded"
        response.message = json.dumps(result, allow_nan=False)
        return response
