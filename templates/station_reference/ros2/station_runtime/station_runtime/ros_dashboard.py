"""Station dashboard backed only by ROS state, image topics and stop services."""

import argparse
import importlib
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from importlib.resources import files
from urllib.parse import urlsplit

from .deployment import camera_topic, health_topic, load_deployment
from .node_parameters import ParameterSpec, station_parameters
from .readiness import Readiness
from .ros_devices import DeviceSubscriber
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
    parser.add_argument("--workspace", default=os.getenv("MMC_STATION_ROOT", ""))
    parser.add_argument("--dependencies", default=os.getenv("MMC_DEPENDENCIES_FILE", ""))
    args = parser.parse_args(remove_ros_args()[1:])
    config = load_deployment(args.config)
    rclpy.init()
    node = Node("dashboard", namespace="/" + config["station_id"])
    parameters = station_parameters(
        node,
        config,
        args.mode,
        config_file=args.config,
        specs={
            "server_host": ParameterSpec(config["dashboard"]["host"], choices=("127.0.0.1",)),
            "server_port": ParameterSpec(config["dashboard"]["port"], minimum=1, maximum=65535),
            "freshness_s": ParameterSpec(float(config["freshness_s"]), minimum=0.01),
            "workspace": ParameterSpec(args.workspace),
            "dependencies": ParameterSpec(args.dependencies),
        },
    )
    config["dashboard"].update(host=parameters["server_host"], port=parameters["server_port"])
    config["freshness_s"] = parameters["freshness_s"]
    args.workspace, args.dependencies = parameters["workspace"], parameters["dependencies"]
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

    def receive_device(descriptor, role, message):
        if descriptor["kind"] == "camera" and role == "preview":
            receive_image(descriptor["id"], message)

    devices = DeviceSubscriber(node, config["station_id"], args.mode, on_message=receive_device)
    discovered_stops = {}

    def update_stops():
        report = devices.report()
        desired = {
            key: value["descriptor"]["services"]["stop"]["name"]
            for key, value in report.items()
            if value["status"] == "online"
            and key not in stops
            and "stop" in value["descriptor"].get("services", {})
        }
        with lock:
            for key, (name, client) in list(discovered_stops.items()):
                if desired.get(key) != name:
                    node.destroy_client(client)
                    del discovered_stops[key]
            for key, name in desired.items():
                if key not in discovered_stops:
                    discovered_stops[key] = (name, node.create_client(Trigger, name))

    discovery_timer = node.create_timer(0.3, update_stops)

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
    extension = None
    if config.get("dashboard_extension"):
        module, factory = config["dashboard_extension"].split(":")
        extension = getattr(importlib.import_module(module), factory)(
            node=node,
            config=config,
            mode=args.mode,
            workspace=args.workspace,
            dependencies=args.dependencies,
        )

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
            if extension:
                try:
                    result = extension.get(
                        "/calibration"
                        if path == "/" and config["dashboard"].get("landing_page") == "calibration"
                        else path
                    )
                    if result is not None:
                        return self.send(*result)
                except (ValueError, KeyError, OSError, RuntimeError) as exc:
                    return self.send(409, json.dumps({"error": str(exc)}).encode())
            if path in {"/", "/devices"}:
                return self.send(200, html, "text/html; charset=utf-8")
            if path == "/api/state":
                device_report = devices.report()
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
                        "devices": device_report,
                        "other_sensors": [],
                    }
                    known = set(state["components"])
                    for key, item in device_report.items():
                        descriptor = item["descriptor"]
                        if key in known or descriptor is None:
                            continue
                        kind = descriptor["kind"]
                        role = "image" if kind == "camera" else "state" if kind == "robot" else None
                        topics = item["topics"]
                        fresh = (
                            topics.get(role, {}).get("fresh", False)
                            if role
                            else bool(topics) and all(t["fresh"] for t in topics.values())
                        )
                        state["components"][key] = {
                            "ready": fresh,
                            "reason": "fresh_data"
                            if fresh
                            else topics.get(role, {}).get("reason", "waiting_for_data"),
                        }
                        if kind == "camera":
                            state["sensors"].append(key)
                        elif kind == "robot":
                            state["robots"].append(
                                {
                                    "id": key,
                                    "namespace": descriptor["topics"]["state"]["name"],
                                    "can_stop": "stop" in descriptor.get("services", {}),
                                }
                            )
                        else:
                            state["other_sensors"].append(key)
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
            if extension and path.startswith("/api/calibration/"):
                try:
                    length = int(self.headers.get("Content-Length", "0"))
                    if not 0 < length <= 65536:
                        raise ValueError("JSON body must be within 64 KiB")
                    payload = json.loads(self.rfile.read(length))
                    if not isinstance(payload, dict):
                        raise ValueError("JSON object required")
                    return self.send(
                        200, json.dumps(extension.post(path, payload), allow_nan=False).encode()
                    )
                except Exception as exc:
                    return self.send(409, json.dumps({"error": str(exc)}).encode())
            key = path.removeprefix("/api/stop/")
            if path == "/api/self_check":
                client = check_client
            elif path.startswith("/api/stop/") and key in stops:
                client = stops[key]
            elif path.startswith("/api/stop/") and key in discovered_stops:
                with lock:
                    entry = discovered_stops.get(key)
                if entry is None:
                    return self.send(503, b'{"error":"device offline"}')
                client = entry[1]
            else:
                return self.send(404, b"{}")
            done = threading.Event()
            try:
                with lock:
                    if not client.service_is_ready():
                        return self.send(503, b'{"error":"ROS service unavailable"}')
                    future = client.call_async(Trigger.Request())
            except Exception:
                return self.send(503, b'{"error":"ROS request unavailable; not retried"}')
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
        if extension is not None:
            extension.close()
        devices.close()
        parameters.close()
        del subscriptions, timer, discovery_timer
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
