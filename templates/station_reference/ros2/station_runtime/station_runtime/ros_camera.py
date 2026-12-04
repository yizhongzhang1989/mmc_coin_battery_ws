"""One camera owner per ROS process; other applications subscribe to its images."""

import argparse
import json
import os
import time

from .deployment import camera_topic, health_topic, load_deployment, load_environment
from .processes import ComponentLock


def open_camera(sensor, mode, workspace):
    if mode == "sim":
        return None, "sim:" + os.getenv("ROS_DOMAIN_ID", "0") + ":" + sensor["id"]
    from industry_cv import CameraConfig, RTSPCamera, USBCamera, USBCameraConfig

    load_environment(sensor.get("env_files", []), workspace)
    if sensor["kind"] == "rtsp":
        prefix = sensor["env_prefix"]
        host = os.environ.get(prefix + "_HOST")
        if not host:
            raise ValueError(f"missing {prefix}_HOST")
        config = CameraConfig(
            host=host,
            username=os.getenv(prefix + "_USERNAME", ""),
            password=os.getenv(prefix + "_PASSWORD", ""),
            port=int(os.getenv(prefix + "_PORT", "554")),
            path=os.getenv(prefix + "_PATH", sensor.get("path", "/")),
        )
        return RTSPCamera(config), f"rtsp:{config.host}:{config.port}:{config.path}"
    variable = sensor["device_env"]
    device = os.environ.get(variable)
    if not device:
        raise ValueError(f"missing {variable}; select the camera by its stable device path")
    return USBCamera(USBCameraConfig(device, **sensor.get("capture", {}))), "usb:" + device


def main():
    import cv2
    import numpy as np
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import CompressedImage, Image
    from std_msgs.msg import String

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--id", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    parser.add_argument("--workspace", default="")
    args = parser.parse_args(remove_ros_args()[1:])
    config = load_deployment(args.config)
    sensor = next(s for s in config["sensors"] if s["id"] == args.id)
    rclpy.init()
    node = Node("camera_" + args.id, namespace="/" + config["station_id"])
    health = node.create_publisher(String, health_topic(config, args.id), 1)
    raw = node.create_publisher(Image, camera_topic(config, args.id), qos_profile_sensor_data)
    jpeg = node.create_publisher(
        CompressedImage, camera_topic(config, args.id) + "/compressed", qos_profile_sensor_data
    )
    camera = lock = None
    sequence = 0
    last_frame = 0.0
    started = time.monotonic()
    try:
        camera, identity = open_camera(sensor, args.mode, args.workspace)
        if args.mode == "sim":
            identity += ":" + config["station_id"]
        lock = ComponentLock(identity)
        if camera is not None:
            camera.start()
        while rclpy.ok():
            begin = time.monotonic()
            error = None
            try:
                if camera is None:
                    pixels = np.zeros((480, 640, 3), dtype=np.uint8)
                    cv2.putText(
                        pixels,
                        "SIMULATED " + args.id,
                        (20, 220),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        1,
                        (0, 220, 255),
                        2,
                    )
                    cv2.putText(
                        pixels,
                        str(sequence + 1),
                        (20, 270),
                        cv2.FONT_HERSHEY_SIMPLEX,
                        1,
                        (255, 255, 255),
                        2,
                    )
                    sequence += 1
                    timestamp = time.time()
                else:
                    frame = camera.read(
                        after_sequence=sequence, timeout_s=0.15, max_age_s=config["freshness_s"]
                    )
                    pixels, sequence = frame.image, frame.sequence
                    timestamp = frame.received_at_unix
                message = Image()
                message.header.frame_id = sensor["frame_id"]
                message.header.stamp.sec = int(timestamp)
                message.header.stamp.nanosec = int((timestamp % 1) * 1_000_000_000)
                message.height, message.width = pixels.shape[:2]
                message.encoding, message.is_bigendian = "bgr8", 0
                message.step = message.width * 3
                message.data = pixels.tobytes()
                raw.publish(message)
                ok, encoded = cv2.imencode(".jpg", pixels, [cv2.IMWRITE_JPEG_QUALITY, 75])
                if not ok:
                    raise RuntimeError("JPEG encoding failed")
                compressed = CompressedImage(
                    header=message.header, format="jpeg", data=encoded.tobytes()
                )
                jpeg.publish(compressed)
                last_frame = timestamp
            except (TimeoutError, RuntimeError) as exc:
                # Driver errors can contain network information: report type, not credentials.
                error = type(exc).__name__
            age = time.time() - last_frame
            health.publish(
                String(
                    data=json.dumps(
                        {
                            "id": args.id,
                            "mode": args.mode,
                            "ready": last_frame > 0 and 0 <= age < config["freshness_s"],
                            "received_unix": last_frame or time.time(),
                            "sequence": sequence,
                            "error": error,
                            "timestamp_semantics": "host image receipt, not exposure",
                        }
                    )
                )
            )
            if not last_frame and time.monotonic() - started > config["startup_timeout_s"]:
                raise RuntimeError("camera did not produce its first frame before the deadline")
            rclpy.spin_once(
                node, timeout_sec=max(0.0, 1 / sensor["publish_hz"] - (time.monotonic() - begin))
            )
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if camera is not None:
            camera.close()
        if lock is not None:
            lock.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
