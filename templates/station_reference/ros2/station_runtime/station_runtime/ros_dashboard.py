"""Station dashboard backed only by ROS state, image topics and stop services."""

import argparse
import json
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from urllib.parse import urlsplit

from .deployment import camera_topic, health_topic, load_deployment
from .readiness import Readiness
from .ros_readiness import subscribe


def main():
    import rclpy
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.utilities import remove_ros_args
    from sensor_msgs.msg import CompressedImage
    from std_msgs.msg import String
    from std_srvs.srv import Trigger

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    args = parser.parse_args(remove_ros_args()[1:])
    config = load_deployment(args.config)
    rclpy.init()
    node = Node("dashboard", namespace="/" + config["station_id"])
    tracker = Readiness(config, args.mode)
    subscriptions = subscribe(node, config, tracker)
    images, phase = {}, {}
    lock = threading.RLock()
    stops = {
        r["id"]: node.create_client(Trigger, r["namespace"] + "/stop") for r in config["robots"]
    }
    check_client = node.create_client(Trigger, "/" + config["station_id"] + "/self_check")

    def receive_image(key, message):
        timestamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
        with lock:
            images[key] = (timestamp, bytes(message.data))

    def receive_phase(message):
        try:
            value = json.loads(message.data)
            if isinstance(value, dict):
                with lock:
                    phase.clear()
                    phase.update(value)
        except ValueError:
            pass

    for sensor in config["sensors"]:
        subscriptions.append(
            node.create_subscription(
                CompressedImage,
                camera_topic(config, sensor["id"]) + "/compressed",
                lambda message, key=sensor["id"]: receive_image(key, message),
                qos_profile_sensor_data,
            )
        )
    subscriptions.append(node.create_subscription(String, "bringup/status", receive_phase, 1))
    health = node.create_publisher(String, health_topic(config, "dashboard"), 1)
    timer = node.create_timer(
        0.2,
        lambda: health.publish(
            String(
                data=json.dumps(
                    {
                        "id": "dashboard",
                        "mode": args.mode,
                        "ready": thread is not None and thread.is_alive(),
                        "received_unix": time.time(),
                    }
                )
            )
        ),
    )
    html = files("station_runtime").joinpath("web/index.html").read_bytes()

    class Handler(BaseHTTPRequestHandler):
        def log_message(self, *_):
            pass

        def send(self, code, body, content_type="application/json"):
            self.send_response(code)
            self.send_header("Content-Type", content_type)
            self.send_header("Content-Length", str(len(body)))
            self.send_header("Cache-Control", "no-store")
            self.send_header("X-Content-Type-Options", "nosniff")
            self.end_headers()
            try:
                self.wfile.write(body)
            except (BrokenPipeError, ConnectionResetError):
                pass

        def do_GET(self):
            path = urlsplit(self.path).path
            if path == "/":
                return self.send(200, html, "text/html; charset=utf-8")
            if path == "/api/state":
                with lock:
                    state = {
                        "station_id": config["station_id"],
                        "mode": args.mode,
                        "phase": dict(phase),
                        "components": tracker.report(),
                        "sensors": [s["id"] for s in config["sensors"]],
                        "robots": [
                            {"id": r["id"], "namespace": r["namespace"]} for r in config["robots"]
                        ],
                        "motion_started_by_bringup": False,
                    }
                return self.send(200, json.dumps(state, allow_nan=False).encode())
            if path.startswith("/camera/") and path.endswith(".jpg"):
                key = path[len("/camera/") : -4]
                with lock:
                    entry = images.get(key)
                if entry is not None and 0 <= time.time() - entry[0] < config["freshness_s"]:
                    return self.send(200, entry[1], "image/jpeg")
                return self.send(503, b'{"error":"no fresh image"}')
            self.send(404, b"{}")

        def do_POST(self):
            # Browser commands require same-origin JSON; plain cross-origin forms cannot send stops.
            origin = self.headers.get("Origin")
            expected = f"http://{config['dashboard']['host']}:{config['dashboard']['port']}"
            if origin != expected or self.headers.get("Content-Type") != "application/json":
                return self.send(403, b'{"error":"same-origin JSON required"}')
            path = urlsplit(self.path).path
            key = path.removeprefix("/api/stop/")
            if path == "/api/self_check":
                client = check_client
            elif path.startswith("/api/stop/") and key in stops:
                client = stops[key]
            else:
                return self.send(404, b"{}")
            if not client.service_is_ready():
                return self.send(503, b'{"error":"ROS service unavailable"}')
            done = threading.Event()
            future = client.call_async(Trigger.Request())
            future.add_done_callback(lambda _: done.set())
            if not done.wait(3):
                return self.send(504, b'{"error":"response unknown; request not retried"}')
            try:
                response = future.result()
                return self.send(
                    200 if response.success else 409,
                    json.dumps({"success": response.success, "message": response.message}).encode(),
                )
            except Exception:
                return self.send(503, b'{"error":"ROS request failed"}')

    server = None
    thread = None
    try:
        server = ThreadingHTTPServer(
            (config["dashboard"]["host"], config["dashboard"]["port"]), Handler
        )
        server.daemon_threads = True
        thread = threading.Thread(target=server.serve_forever, daemon=True)
        thread.start()
        print(
            f"Dashboard: http://{config['dashboard']['host']}:{config['dashboard']['port']}",
            flush=True,
        )
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    except Exception:
        if rclpy.ok():
            raise
    finally:
        if server is not None:
            server.shutdown()
            server.server_close()
        if thread is not None:
            thread.join(timeout=2)
        del subscriptions, timer
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
