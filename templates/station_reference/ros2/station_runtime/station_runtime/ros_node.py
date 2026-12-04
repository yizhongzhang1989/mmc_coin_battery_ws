"""ROS 2 observation adapter; no command publishers or motion clients."""

import json

from rclpy.node import Node
from rclpy.qos import QoSProfile, ReliabilityPolicy
from robot_status_redis.mirror import create_mirror
from std_msgs.msg import String
from std_srvs.srv import Trigger

from .node_parameters import ParameterSpec, station_parameters
from .ros_devices import DeviceSubscriber
from .runtime import StationRuntime


class StationObservationNode(Node):
    def __init__(self, runtime: StationRuntime, *, discovery_mode=None, config_file=None, **kwargs):
        super().__init__("station", namespace="/" + runtime.config.station_id, **kwargs)
        if runtime.config.mode != "ros_observe":
            self.destroy_node()
            raise ValueError("ROS observation node requires ros_observe mode")
        self.runtime = runtime
        self.parameters = station_parameters(
            self,
            {"station_id": runtime.config.station_id},
            discovery_mode or "ros_observe",
            config_file=config_file,
            specs={
                "publish_hz": ParameterSpec(5.0, minimum=0.1, maximum=100.0),
                "feedback_timeout_s": ParameterSpec(
                    runtime.config.feedback_timeout_s, choices=(runtime.config.feedback_timeout_s,)
                ),
            },
        )
        self.devices = (
            DeviceSubscriber(self, runtime.config.station_id, discovery_mode)
            if discovery_mode
            else None
        )
        self.mirror = create_mirror(self, self.parameters, ttl_s=runtime.config.feedback_timeout_s)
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
        self.status_timer = self.create_timer(1 / self.parameters["publish_hz"], self._publish)

    def destroy_node(self):
        if getattr(self, "mirror", None):
            self.mirror.close()
        if hasattr(self, "parameters"):
            self.parameters.close()
        if getattr(self, "devices", None):
            self.devices.close()
        return super().destroy_node()

    def _receive(self, robot_id, message):
        try:
            state = json.loads(message.data)
        except (ValueError, TypeError):
            state = None
        self.runtime.observations.receive(robot_id, state)

    def _publish(self):
        status = self.runtime.status()
        if self.devices:
            status["devices"] = self.devices.report()
        if self.mirror:
            status["state_store_error"] = self.mirror.error
            self.mirror.publish(status)
        self.status_publisher.publish(String(data=json.dumps(status, allow_nan=False)))

    def _check(self, request, response):
        result = self.runtime.execute("self_check")
        response.success = result["state"] == "succeeded"
        response.message = json.dumps(result, allow_nan=False)
        return response
