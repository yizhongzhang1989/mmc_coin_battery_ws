"""Fresh ROS images in the vision Frame contract; never opens a physical camera."""

import json
import math
import threading
import time
import uuid


class RosImageSource:
    def __init__(
        self,
        topic,
        health_topic,
        *,
        mode="hardware",
        config_file=None,
        config_key="",
        node_name=None,
    ):
        if not topic.startswith("/") or not health_topic.startswith("/"):
            raise ValueError("camera topics must be absolute")
        if mode not in {"sim", "hardware"}:
            raise ValueError("camera mode must be sim or hardware")
        self.topic, self.health_topic, self.mode = topic, health_topic, mode
        self.config_file, self.config_key = config_file, config_key
        self.node_name = node_name or "station_image_consumer_" + uuid.uuid4().hex[:12]
        self._parameters = None
        self._condition = threading.Condition()
        self._frame = None
        self._health = None
        self._health_received = 0.0
        self._sequence = 0
        self._last_stamp = 0.0
        self._context = self._node = self._executor = self._thread = None

    def start(self):
        import rclpy
        from rclpy.context import Context
        from rclpy.executors import SingleThreadedExecutor
        from rclpy.node import Node
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from rclpy.signals import SignalHandlerOptions
        from robot_runtime_common.parameters import ParameterSpec
        from robot_status_redis.parameters import configure
        from sensor_msgs.msg import Image
        from std_msgs.msg import String

        if self._context is not None:
            raise RuntimeError("ROS image subscriber already started")
        self._context = Context()
        rclpy.init(context=self._context, signal_handler_options=SignalHandlerOptions.NO)
        self._node = Node(self.node_name, context=self._context, use_global_arguments=False)
        self._parameters = configure(
            self._node,
            {
                "image_topic": ParameterSpec(self.topic, choices=(self.topic,)),
                "health_topic": ParameterSpec(self.health_topic, choices=(self.health_topic,)),
                "mode": ParameterSpec(self.mode, choices=(self.mode,)),
                "health_timeout_s": ParameterSpec(2.0, minimum=0.01, maximum=30.0),
            },
            config_file=self.config_file,
            config_key=self.config_key,
        )
        self._node.create_subscription(
            Image,
            self.topic,
            self._receive,
            QoSProfile(depth=1, reliability=ReliabilityPolicy.BEST_EFFORT),
        )
        self._node.create_subscription(String, self.health_topic, self._receive_health, 1)
        self._executor = SingleThreadedExecutor(context=self._context)
        self._executor.add_node(self._node)
        self._thread = threading.Thread(target=self._spin, daemon=True)
        self._thread.start()
        return self

    def _spin(self):
        from rclpy.executors import ExternalShutdownException

        try:
            self._executor.spin()
        except ExternalShutdownException:
            pass
        except Exception:
            if self._context is not None and self._context.ok():
                raise

    def _receive_health(self, message):
        try:
            health = json.loads(message.data)
        except (ValueError, TypeError):
            health = None
        with self._condition:
            self._health, self._health_received = health, time.monotonic()
            self._condition.notify_all()

    def _receive(self, message):
        import numpy as np
        from industry_cv import Frame

        stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        age = time.time() - stamp
        with self._condition:
            if (
                message.encoding != "bgr8"
                or message.width <= 0
                or message.height <= 0
                or message.step < message.width * 3
                or len(message.data) != message.height * message.step
                or not math.isfinite(age)
                or age < -0.5
            ):
                self._frame = None
                self._condition.notify_all()
                return
            if stamp <= self._last_stamp:
                return
            pixels = np.frombuffer(bytes(message.data), dtype=np.uint8).reshape(
                message.height, message.step
            )
            pixels = pixels[:, : message.width * 3].reshape(message.height, message.width, 3).copy()
            self._last_stamp = stamp
            self._sequence += 1
            self._frame = Frame(pixels, self._sequence, stamp, time.monotonic() - max(age, 0), 1)
            self._condition.notify_all()

    def read(self, *, after_sequence=0, timeout_s=8.0, max_age_s=0.5):
        from industry_cv import Frame

        if not all(math.isfinite(v) and v > 0 for v in (timeout_s, max_age_s)):
            raise ValueError("timeout and max age must be positive and finite")
        if self._context is None:
            raise RuntimeError("ROS image subscriber is not started")
        deadline = time.monotonic() + timeout_s
        with self._condition:
            while True:
                frame, health = self._frame, self._health
                health_ok = (
                    isinstance(health, dict)
                    and health.get("ready") is True
                    and health.get("mode") == self.mode
                    and time.monotonic() - self._health_received
                    < self._parameters["health_timeout_s"]
                )
                if (
                    health_ok
                    and frame is not None
                    and frame.sequence > after_sequence
                    and 0 <= time.monotonic() - frame.received_monotonic <= max_age_s
                ):
                    return Frame(
                        frame.image.copy(),
                        frame.sequence,
                        frame.received_at_unix,
                        frame.received_monotonic,
                        frame.connection_id,
                    )
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    raise TimeoutError("no fresh ROS image with matching sensor mode/health")
                self._condition.wait(timeout=remaining)

    def close(self):
        if self._context is None:
            return
        self._executor.shutdown(timeout_sec=2)
        self._thread.join(timeout=2)
        self._parameters.close()
        self._node.destroy_node()
        self._context.try_shutdown()
        self._context = None

    def __enter__(self):
        return self.start()

    def __exit__(self, *args):
        self.close()
