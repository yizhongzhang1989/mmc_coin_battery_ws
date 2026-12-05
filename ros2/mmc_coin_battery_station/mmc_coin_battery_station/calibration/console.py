"""Site calibration console extension. ROS devices join dynamically; startup is passive."""

import copy
import hashlib
import json
import mimetypes
import os
import re
import subprocess
import sys
import threading
import time
import uuid
from importlib.resources import files
from pathlib import Path
from urllib.parse import unquote

from station_runtime.deployment import resolve_dependency
from station_runtime.ros_devices import DeviceSubscriber

from .console_sessions import CalibrationSessions, safe_child


class CalibrationConsole:
    def __init__(self, *, node, config, mode, workspace, dependencies):
        self.node, self.config, self.mode = node, config, mode
        self.workspace = Path(workspace).resolve() if workspace else None
        self.dependencies = dependencies
        self.lock = threading.RLock()
        self.post_lock = threading.Lock()
        self.closed = threading.Event()
        self.cancel = threading.Event()
        self.thread = None
        self.worker = None
        self.devices = None
        self.store = None
        self.clients, self.controls, self.information = {}, {}, {}
        self.robot_instances = {}
        self.feedback, self.failures = {}, {}
        self.active_session = None
        self.source = None
        self.workflow = None
        self.board = None
        self.overlay = None
        self.job = None
        self.preview = None
        self.requests = {}
        self.assets = {}
        self.teleop = None
        self.teleop_thread = None
        self.teleop_subscription = None
        self.observation_publisher = None

    def _start(self):
        with self.lock:
            if self.thread is not None:
                return
            if self.workspace is None or not self.dependencies:
                raise RuntimeError("launch with the station workspace and dependency manifest")
            root = resolve_dependency(self.dependencies, "industry_cv")
            self.toolkit = root / "third_party/camera_calibration_toolkit"
            self.default_pattern = json.loads(
                (
                    self.toolkit / "sample_data/apriltag_test_images/chessboard_config.json"
                ).read_text()
            )
            self.store = CalibrationSessions(
                self.workspace / ".runtime/calibration_console" / self.config["station_id"],
                self.toolkit,
                self.mode,
            )
            for robot in self.config["robots"]:
                root = resolve_dependency(self.dependencies, robot["dependency"])
                package = safe_child(root, robot["module"].replace(".", "/"))
                self.assets[robot["id"]] = dict(
                    model=package / "assets/model",
                    vendor=package / "web/vendor",
                    dashboard=f"http://127.0.0.1:{robot['ports'][self.mode]}",
                )
            # Robot clients and the selected image source own their data streams.
            # The console needs discovery only, not a second subscription to every camera.
            self.devices = DeviceSubscriber(
                self.node, self.config["station_id"], self.mode, subscribe_data=False
            )
            from std_msgs.msg import String

            self.observation_publisher = self.node.create_publisher(
                String, f"/{self.config['station_id']}/calibration/observation", 1
            )
            self.thread = threading.Thread(target=self._observe, daemon=True)
            self.thread.start()

    def catalog(self):
        return {
            key: value["descriptor"]
            for key, value in self.devices.report().items()
            if value["status"] == "online"
        }

    def _robot(self, robot_id):
        from robot_application_toolkit.console_control import ConsoleControl
        from robot_application_toolkit.ros_state import RosRobotClient

        descriptor = self.catalog().get(robot_id)
        if descriptor is None or descriptor["kind"] != "robot":
            raise RuntimeError("robot is offline or has a conflicting declaration")
        with self.lock:
            if (
                robot_id in self.clients
                and self.robot_instances[robot_id] != descriptor["instance_id"]
            ):
                if self.controls[robot_id].snapshot()["active"]:
                    self.controls[robot_id].stop(
                        "device instance changed; explicit reconnection required"
                    )
                raise RuntimeError("device instance changed; inspect and reconnect the controller")
            if robot_id not in self.clients:
                client = RosRobotClient.from_device(descriptor, mode=self.mode, timeout=0.7)
                self.clients[robot_id] = client
                self.controls[robot_id] = ConsoleControl(client, self.mode)
                self.robot_instances[robot_id] = descriptor["instance_id"]
                presentation = descriptor.get("presentation", {})
                package = presentation.get("package", "")
                if re.fullmatch(r"[A-Za-z_][\w.]*", package) and presentation.get("dependency"):
                    root = resolve_dependency(self.dependencies, presentation["dependency"])
                    package_root = safe_child(root, package.replace(".", "/"))
                    dashboard = presentation.get("dashboard_url", "")
                    if not re.fullmatch(r"http://127\.0\.0\.1:[0-9]{1,5}", dashboard):
                        dashboard = None
                    self.assets[robot_id] = dict(
                        model=package_root / "assets/model",
                        vendor=package_root / "web/vendor",
                        dashboard=dashboard,
                    )
            return self.clients[robot_id]

    def _start_teleop(self, robot_id, key, topic):
        from rclpy.qos import qos_profile_sensor_data
        from robot_application_toolkit.teleop import TeleopConfig, TeleopGate
        from sensor_msgs.msg import Joy

        self._idle()
        if self.teleop_thread and self.teleop_thread.is_alive():
            raise RuntimeError("finish the existing SpaceMouse session first")
        if not isinstance(topic, str) or not re.fullmatch(r"(/[A-Za-z_][A-Za-z0-9_]*)+", topic):
            raise ValueError("select an absolute ROS Joy topic")
        control = self.controls[robot_id]
        control.check(key, idle=True)
        if "servo_twist" not in control.info["capabilities"]:
            raise ValueError("controller does not support velocity teaching")
        gate = TeleopGate(TeleopConfig(linear_speed=0.01, angular_speed=0.08, require_deadman=True))
        self.teleop = dict(robot_id=robot_id, topic=topic, active=True, status=gate.reason)
        gate_lock = threading.Lock()
        last_stamp = [0.0]

        def receive(message):
            stamp = message.header.stamp.sec + message.header.stamp.nanosec / 1e9
            with gate_lock:
                if not 0 <= time.time() - stamp <= 0.15 or stamp <= last_stamp[0]:
                    gate.inhibit("stale_stamp")
                elif self.node.count_publishers(topic) != 1:
                    gate.inhibit("ambiguous_input_publishers")
                else:
                    gate.receive(message.axes, message.buttons, time.monotonic())
                    last_stamp[0] = stamp

        self.teleop_subscription = self.node.create_subscription(
            Joy, topic, receive, qos_profile_sensor_data
        )

        def run():
            try:
                while not self.closed.wait(0.04) and self.teleop["active"]:
                    control.check(key)
                    with gate_lock:
                        command = gate.sample(time.monotonic())
                        self.teleop["status"] = gate.reason
                    if command is not None:
                        control.execute(
                            key,
                            "twist",
                            {"linear": list(command[:3]), "angular": list(command[3:])},
                        )
            except Exception as exc:
                self.teleop["status"] = str(exc)
            finally:
                self.teleop["active"] = False
                control.stop()
                subscription = self.teleop_subscription
                self.teleop_subscription = None
                # Entity destruction must run between wait sets on the owning executor.
                # A foreign teaching thread can otherwise invalidate Humble's QoS handles.
                if self.node.executor and self.node.context.ok():
                    self.node.executor.create_task(self.node.destroy_subscription, subscription)

        self.teleop_thread = threading.Thread(target=run, daemon=True)
        self.teleop_thread.start()
        return copy.deepcopy(self.teleop)

    def _observe(self):
        from robot_application_toolkit.console_control import fresh_state

        last_info = {}
        while not self.closed.wait(0.1):
            for key, descriptor in self.catalog().items():
                if descriptor["kind"] != "robot":
                    continue
                try:
                    client = self._robot(key)
                    state = fresh_state(client, self.mode, require_healthy=False)
                    if key not in self.information and time.monotonic() - last_info.get(key, 0) > 2:
                        last_info[key] = time.monotonic()
                        self.information[key] = client.info()
                    with self.lock:
                        self.feedback[key] = (time.monotonic(), state)
                        self.failures.pop(key, None)
                except Exception as exc:
                    with self.lock:
                        self.feedback.pop(key, None)
                        self.failures[key] = str(exc)
            with self.lock:
                source, workflow, identity = self.source, self.workflow, self.active_session
            if source is None or workflow is None:
                continue
            try:
                import cv2

                frame = source.read(timeout_s=0.1, max_age_s=0.4)
                observation = workflow.observe(frame.image)
                solution = self.store.solution(identity)
                if observation["found"] and solution and solution.get("intrinsics"):
                    from industry_cv import estimate_board_pose

                    intrinsic = solution["intrinsics"]
                    samples = self.store.read(identity)["samples"]
                    if samples and samples[0]["image_size"] == observation["image_size"]:
                        observation["pose"] = estimate_board_pose(
                            observation,
                            intrinsic["camera_matrix"],
                            intrinsic["distortion_coefficients"],
                        )
                    else:
                        observation["pose_error"] = "image resolution differs from calibration"
                canvas = frame.image.copy()
                for x, y in observation.get("image_points", []):
                    cv2.circle(canvas, (round(x), round(y)), 3, (80, 230, 120), -1)
                ok, encoded = cv2.imencode(".jpg", canvas)
                with self.lock:
                    if identity == self.active_session:
                        self.board = {**observation, "timestamp": frame.received_at_unix}
                        if ok:
                            self.overlay = (frame.received_at_unix, encoded.tobytes())
                        from std_msgs.msg import String

                        self.observation_publisher.publish(
                            String(
                                data=json.dumps(
                                    {
                                        "schema_version": 1,
                                        "session_id": identity,
                                        "mode": self.mode,
                                        "observation": self.board,
                                        "motion_authorized": False,
                                    },
                                    allow_nan=False,
                                )
                            )
                        )
            except Exception as exc:
                with self.lock:
                    if identity == self.active_session:
                        self.board = {"found": False, "count": 0, "error": str(exc)}

    def select(self, identity):
        from industry_cv import CameraCalibration
        from station_runtime.ros_image_source import RosImageSource

        self._idle()
        if any(c.snapshot()["active"] for c in self.controls.values()):
            raise RuntimeError("release teaching control before switching capture sessions")
        value = self.store.read(identity)
        camera = self.catalog().get(value["camera_id"])
        if camera is None or camera["kind"] != "camera":
            raise RuntimeError("selected camera is unavailable")
        if "health" not in camera["topics"]:
            raise ValueError("capture camera must declare its mode/health topic")
        source = RosImageSource(
            camera["topics"]["image"]["name"], camera["topics"]["health"]["name"], mode=self.mode
        ).start()
        workflow = CameraCalibration(self.toolkit, value["pattern"])
        with self.lock:
            previous = self.source
            self.source, self.workflow, self.active_session = source, workflow, identity
            self.board = self.overlay = self.preview = None
        if previous:
            previous.close()
        return value

    def _idle(self):
        if self.worker and self.worker.is_alive():
            raise RuntimeError("wait for or cancel the current calibration job")
        if self.teleop and self.teleop["active"]:
            raise RuntimeError("finish SpaceMouse teaching before capture or another operation")
        if self.teleop_thread and self.teleop_thread.is_alive():
            raise RuntimeError("wait for SpaceMouse stop cleanup before another operation")

    def _submit(self, kind, callback):
        self._idle()
        self.cancel.clear()
        self.job = {"id": uuid.uuid4().hex, "kind": kind, "status": "running", "progress": 0}
        source_session = self.active_session
        if source_session:
            self.store.event(source_session, "job_started", copy.deepcopy(self.job))

        def run():
            try:
                result = callback()
                with self.lock:
                    self.job.update(status="succeeded", result=result)
                if source_session:
                    self.store.event(
                        source_session, "job_succeeded", {"id": self.job["id"], "kind": kind}
                    )
            except Exception as exc:
                with self.lock:
                    self.job.update(
                        status="cancelled" if self.cancel.is_set() else "failed", error=str(exc)
                    )
                if source_session:
                    self.store.event(
                        source_session,
                        "job_failed",
                        {
                            "id": self.job["id"],
                            "kind": kind,
                            "status": self.job["status"],
                            "error": str(exc),
                        },
                    )

        self.worker = threading.Thread(target=run, daemon=True)
        self.worker.start()
        return copy.deepcopy(self.job)

    def _capture(self, identity, split, source=None):
        from robot_application_toolkit.console_control import fresh_state

        from .acquisition import board_displacement

        value = self.store.read(identity)
        client = self._robot(value["robot_id"])
        reader, workflow = self.source, self.workflow
        if reader is None or identity != self.active_session:
            raise RuntimeError("select the capture session first")
        before = fresh_state(client, self.mode)
        control = self.controls[value["robot_id"]]
        if (
            before["control_lease"]["active"]
            and before["control_lease"].get("owner") != control.owner
        ):
            raise RuntimeError("another controller owns the robot; finish teaching before capture")
        first = reader.read(timeout_s=2, max_age_s=0.25)
        observation1 = workflow.observe(first.image)
        if self.cancel.wait(0.5):
            raise RuntimeError("capture cancelled")
        frame = reader.read(after_sequence=first.sequence, timeout_s=2, max_age_s=0.25)
        observation = workflow.observe(frame.image)
        after = fresh_state(client, self.mode)
        if before["control_lease"].get("owner") != after["control_lease"].get("owner"):
            raise RuntimeError("control ownership changed during capture")
        if not observation1.get("found") or board_displacement(observation1, observation) > 2:
            raise RuntimeError("board was not stable across independent frames")
        if self.cancel.is_set():
            raise RuntimeError("capture cancelled")
        return self.store.append(
            identity,
            image=frame.image,
            before=before,
            after=after,
            observation=observation,
            timestamp=frame.received_at_unix,
            split=split,
            source=source,
        )

    def _solve_job(self, identity):
        log_path = self.store.directory(identity) / ("solve_" + uuid.uuid4().hex[:12] + ".log")
        environment = dict(
            os.environ,
            OPENBLAS_NUM_THREADS="1",
            OMP_NUM_THREADS="1",
            MKL_NUM_THREADS="1",
            MPLBACKEND="Agg",
        )
        with log_path.open("w") as log:
            process = subprocess.Popen(
                [
                    sys.executable,
                    "-m",
                    "mmc_coin_battery_station.calibration.console_solver",
                    "--root",
                    str(self.store.root.parent),
                    "--toolkit",
                    str(self.toolkit),
                    "--mode",
                    self.mode,
                    "--session",
                    identity,
                ],
                stdout=log,
                stderr=subprocess.STDOUT,
                env=environment,
            )
            try:
                while process.poll() is None:
                    if self.cancel.wait(0.1):
                        raise RuntimeError("calibration cancelled; incomplete output retained")
                if process.returncode != 0:
                    raise RuntimeError("calibration worker failed: " + log_path.read_text()[-2000:])
            finally:
                if process.poll() is None:
                    process.terminate()
                    try:
                        process.wait(timeout=3)
                    except subprocess.TimeoutExpired:
                        process.kill()
                        process.wait(timeout=3)
        result = self.store.solution(identity)
        return {"id": result["id"], "status": result["status"]}

    def _replay(self, key, confirmed):
        from .acquisition import pose_distance

        if confirmed is not True or self.preview is None:
            raise ValueError("review the replay and confirm the board/tool setup and clear path")
        preview = self.preview
        if time.monotonic() - preview["created"] > 60:
            raise ValueError("replay preview expired; inspect a fresh starting state")
        plan = preview["plan"]
        value = self.store.read(plan["source_session"])
        control = self.controls[value["robot_id"]]
        state = control.check(key, idle=True)
        delta, angle = pose_distance(state["tcp_pose"], plan["start"])
        if delta > 0.001 or angle > 0.01 or state["frames"] != plan["frames"]:
            raise ValueError("robot moved or frames changed after replay preview")
        self.preview = None
        # New observations go into a new session and never overwrite their source.
        target = self.store.create(
            robot_id=value["robot_id"],
            camera_id=value["camera_id"],
            pattern=value["pattern"],
            calibration_mode=value["calibration_mode"],
            frames=value["frames"],
            name=value["name"] + " · 重采",
            board_frame=value["board_frame"],
            setup_id=value["setup_id"],
        )
        self.active_session = target["id"]
        self.store.event(target["id"], "replay_started", plan)
        try:
            for index, point in enumerate(plan["waypoints"]):
                if self.cancel.is_set():
                    raise RuntimeError("replay cancelled")
                motion = control.execute(key, "move_pose", {**plan, "pose": point["pose"]})
                deadline = time.monotonic() + motion.get("duration", 30) + 10
                while True:
                    control.check(key)
                    if self.cancel.is_set() or time.monotonic() >= deadline:
                        raise RuntimeError("replay interrupted or motion timed out")
                    result = control.client.motion(motion["id"])
                    if result["status"] in {"succeeded", "cancelled", "aborted"}:
                        if result["status"] != "succeeded":
                            raise RuntimeError("recorded pose was not reached: " + result["status"])
                        break
                    self.cancel.wait(0.05)
                if self.cancel.wait(0.7):
                    raise RuntimeError("replay cancelled")
                self._capture(
                    target["id"],
                    point["split"],
                    source={"session": value["id"], "sample": point["id"]},
                )
                with self.lock:
                    self.job["progress"] = index + 1
            self.store.event(target["id"], "replay_completed", {"count": len(plan["waypoints"])})
            return {"session": target["id"], "captured": len(plan["waypoints"])}
        except Exception as exc:
            self.store.event(target["id"], "replay_failed", {"error": str(exc)})
            raise
        finally:
            control.stop()

    def state(self):
        catalog = self.catalog()
        with self.lock:
            robots = []
            for key, descriptor in catalog.items():
                if descriptor["kind"] != "robot":
                    continue
                entry = self.feedback.get(key)
                state = entry[1] if entry and time.monotonic() - entry[0] < 0.5 else None
                info = self.information.get(key, {})
                # Bind added instances of an existing model to the declared local model assets.
                asset_key = (
                    key
                    if key in self.assets
                    else next(
                        (
                            known
                            for known in self.assets
                            if self.information.get(known, {}).get("name") == info.get("name")
                            and info.get("name")
                        ),
                        None,
                    )
                )
                robots.append(
                    dict(
                        id=key,
                        state=state,
                        error=self.failures.get(key),
                        info=info,
                        model_url=f"/calibration-assets/robot/{asset_key}/model.urdf"
                        if asset_key
                        else None,
                        dashboard_url=self.assets.get(key, {}).get("dashboard"),
                        control=self.controls[key].snapshot() if key in self.controls else None,
                        read_only=getattr(self.clients.get(key), "read_only", False),
                    )
                )
            selected = self.store.read(self.active_session) if self.active_session else None
            if selected:
                started = {
                    e["details"]["id"]: e["details"]
                    for e in selected["events"]
                    if e["kind"] == "job_started"
                }
                finished = {
                    e["details"]["id"]
                    for e in selected["events"]
                    if e["kind"] in {"job_succeeded", "job_failed"}
                }
                current = self.job["id"] if self.worker and self.worker.is_alive() else None
                selected["unfinished_jobs"] = [
                    v for k, v in started.items() if k not in finished and k != current
                ]
            solution = self.store.solution(self.active_session) if self.active_session else None
            board = copy.deepcopy(self.board)
            if board:
                board["fresh"] = 0 <= time.time() - board.get("timestamp", 0) < 0.5
            return dict(
                mode=self.mode,
                robots=robots,
                cameras=[
                    {"id": key, "descriptor": d}
                    for key, d in catalog.items()
                    if d["kind"] == "camera"
                ],
                sessions=self.store.list(),
                selected=selected,
                solution=solution,
                board=board,
                job=copy.deepcopy(self.job),
                teleop=copy.deepcopy(self.teleop),
                default_pattern=self.default_pattern,
                scene=self.scene(selected),
            )

    def scene(self, selected):
        """Publish explicit frame edges, never guessed inter-robot placements."""
        from robot_application_toolkit.tool_geometry import pose_matrix

        edges, cameras, boards = [], {}, {}
        if selected is None:
            return {"edges": [], "cameras": [], "boards": [], "root": None}
        latest = {}
        for summary in reversed(self.store.list()):
            if summary.get("setup_id") != selected["setup_id"] or not summary["solutions"]:
                continue
            latest[
                (
                    summary["robot_id"],
                    summary["camera_id"],
                    summary["board_frame"],
                    summary["calibration_mode"],
                )
            ] = summary
        for summary in latest.values():
            feedback = self.feedback.get(summary["robot_id"])
            if not feedback or time.monotonic() - feedback[0] >= 0.5:
                continue
            if feedback[1]["frames"] != summary["frames"]:
                continue
            result = self.store.solution(summary["id"])
            handeye = result.get("handeye")
            if not handeye:
                continue
            base, tcp = (f"robot/{summary['robot_id']}/{frame}" for frame in ("base", "tcp"))
            camera, board = "camera/" + summary["camera_id"], "board/" + summary["board_frame"]
            if summary["calibration_mode"] == "eye_in_hand":
                chain = [
                    (tcp, camera, handeye["cam2end_matrix"]),
                    (base, board, handeye["target2base_matrix"]),
                ]
            else:
                chain = [
                    (camera, base, handeye["base2cam_matrix"]),
                    (tcp, board, handeye["target2end_matrix"]),
                ]
            edges.extend(
                dict(parent=a, child=b, matrix=m, source=summary["id"], candidate=True)
                for a, b, m in chain
            )
            cameras[camera] = {"id": summary["camera_id"], "frame": camera}
            samples = self.store.read(summary["id"])["samples"]
            boards[board] = dict(
                id=summary["board_frame"],
                frame=board,
                points=samples[0]["observation"].get("object_points_m", []) if samples else [],
            )
        for key, (received, state) in self.feedback.items():
            if time.monotonic() - received < 0.5 and state.get("tcp_pose"):
                edges.append(
                    dict(
                        parent=f"robot/{key}/base",
                        child=f"robot/{key}/tcp",
                        matrix=pose_matrix(state["tcp_pose"]).tolist(),
                        source="measured ROS feedback",
                    )
                )
        if (
            self.board
            and self.board.get("pose")
            and 0 <= time.time() - self.board.get("timestamp", 0) < 0.5
        ):
            observed = "board/" + selected["board_frame"] + "/observed"
            edges.append(
                dict(
                    parent="camera/" + selected["camera_id"],
                    child=observed,
                    matrix=self.board["pose"]["board_to_camera"],
                    source="live board observation",
                )
            )
            boards[observed] = dict(
                id=selected["board_frame"] + " 实时观测",
                frame=observed,
                points=self.board.get("object_points_m", []),
            )
        return dict(
            root=f"robot/{selected['robot_id']}/base",
            edges=edges,
            cameras=list(cameras.values()),
            boards=list(boards.values()),
        )

    def get(self, path):
        if not (
            path == "/calibration"
            or path.startswith(
                ("/api/calibration/", "/calibration-assets/", "/calibration-reports/")
            )
        ):
            return None
        self._start()
        if path == "/calibration":
            return (
                200,
                files("station_runtime").joinpath("web/calibration.html").read_bytes(),
                "text/html; charset=utf-8",
            )
        if path == "/api/calibration/state":
            return 200, json.dumps(self.state(), allow_nan=False).encode(), "application/json"
        if path == "/api/calibration/board.jpg":
            if self.overlay and 0 <= time.time() - self.overlay[0] < 0.5:
                return 200, self.overlay[1], "image/jpeg"
            return 503, b"{}", "application/json"
        if path.startswith("/calibration-assets/web/"):
            name = path.removeprefix("/calibration-assets/web/")
            if name not in {"calibration.js", "calibration.css", "calibration_scene.js"}:
                raise ValueError("unknown console asset")
            return (
                200,
                files("station_runtime").joinpath("web/" + name).read_bytes(),
                mimetypes.guess_type(name)[0],
            )
        if path.startswith("/calibration-assets/vendor/"):
            asset = next((a for a in self.assets.values() if a["vendor"].is_dir()), None)
            if asset is None:
                raise RuntimeError("declare a local controller viewer asset package")
            file = safe_child(
                asset["vendor"], unquote(path.removeprefix("/calibration-assets/vendor/"))
            )
        elif path.startswith("/calibration-assets/robot/"):
            key, name = unquote(path.removeprefix("/calibration-assets/robot/")).split("/", 1)
            asset = self.assets[key]
            if name == "model.urdf":
                info = self.information.get(key, {})
                candidate = safe_child(asset["model"], str(info.get("end_effector", "")) + ".urdf")
                if candidate.is_file():
                    file = candidate
                elif (asset["model"] / "model.urdf").is_file():
                    file = asset["model"] / "model.urdf"
                else:
                    urdfs = list(asset["model"].glob("*.urdf"))
                    if len(urdfs) != 1:
                        raise ValueError("controller model selection is unavailable")
                    file = urdfs[0]
            else:
                file = safe_child(asset["model"], name)
        elif path.startswith("/calibration-reports/"):
            identity, name = unquote(path.removeprefix("/calibration-reports/")).split("/", 1)
            file = safe_child(self.store.directory(identity), name)
        else:
            return 404, b"{}", "application/json"
        if not file.is_file() or file.suffix.lower() not in {
            ".js",
            ".stl",
            ".urdf",
            ".dae",
            ".png",
            ".jpg",
            ".html",
            ".json",
            ".css",
            ".txt",
        }:
            raise ValueError("unknown artifact")
        return (
            200,
            file.read_bytes(),
            mimetypes.guess_type(file.name)[0] or "application/octet-stream",
        )

    def post(self, path, payload):
        self._start()
        action = path.removeprefix("/api/calibration/")
        if action == "heartbeat":
            self.controls[payload["robot_id"]].heartbeat(payload["session_key"])
            return {"ok": True}
        if action == "stop":
            self.cancel.set()
            if self.teleop:
                self.teleop["active"] = False
            control = self.controls.get(payload["robot_id"])
            if control:
                if control.client.read_only:
                    raise RuntimeError(
                        "read-only robot: use its existing controller for stop/recovery"
                    )
                control.stop(external=True)
                if self.teleop_thread and self.teleop_thread.is_alive():
                    self.teleop_thread.join(timeout=3)
                    if self.teleop_thread.is_alive():
                        raise RuntimeError(
                            "SpaceMouse cleanup still pending; inspect before recovery"
                        )
                if (control.snapshot()["fault"] or "").startswith("cleanup_failed"):
                    raise RuntimeError(control.snapshot()["fault"])
            return {"ok": True, "control": control.snapshot() if control else None}
        request_id = payload.get("request_id")
        if not isinstance(request_id, str) or not 1 <= len(request_id) <= 128:
            raise ValueError("unique request_id required; unknown results must not be retried")
        fingerprint = hashlib.sha256(
            json.dumps([path, payload], sort_keys=True).encode()
        ).hexdigest()
        with self.post_lock:
            previous = self.requests.get(request_id)
            if previous:
                if previous[0] != fingerprint:
                    raise ValueError("request_id conflict")
                if previous[2]:
                    raise RuntimeError(previous[2])
                return copy.deepcopy(previous[1])
            # Never evict records within this console process and inadvertently re-execute.
            if len(self.requests) >= 4096:
                raise RuntimeError(
                    "console transaction history full; restart when all work is stopped"
                )
            try:
                result = self._post(action, payload)
                self.requests[request_id] = (fingerprint, copy.deepcopy(result), None)
                return result
            except Exception as exc:
                self.requests[request_id] = (fingerprint, None, str(exc))
                raise

    def _post(self, action, payload):
        from robot_application_toolkit.console_control import fresh_state

        if action == "create":
            self._idle()
            robot = self._robot(payload["robot_id"])
            state = fresh_state(robot, self.mode, require_healthy=False)
            if payload["camera_id"] not in self.catalog():
                raise ValueError("select an online camera")
            value = self.store.create(
                robot_id=payload["robot_id"],
                camera_id=payload["camera_id"],
                pattern=payload["pattern"],
                calibration_mode=payload["calibration_mode"],
                frames=state["frames"],
                name=payload.get("name", ""),
                board_frame=payload["board_frame"],
                setup_id=payload["setup_id"],
            )
            return self.select(value["id"])
        if action == "select":
            return self.select(payload["id"])
        if action in {"acquire", "recover", "teach"}:
            if action == "recover":
                self._idle()
                robot_id = payload["robot_id"]
                control = self.controls.get(robot_id)
                if control and (control.snapshot()["active"] or control.snapshot()["stopping"]):
                    raise RuntimeError("stop the existing teaching session before reconnecting")
                # Explicit reconnection discards the old server fence; it never reacquires a lease.
                with self.lock:
                    if control:
                        control.close()
                        self.clients.pop(robot_id).close()
                        self.controls.pop(robot_id)
                    self.information.pop(robot_id, None)
                    client = self._robot(robot_id)
                    self.information[robot_id] = client.info()
                return self.controls[robot_id].acknowledge()
            self._robot(payload["robot_id"])
            control = self.controls[payload["robot_id"]]
            if action == "acquire":
                self._idle()
                return {
                    "session_key": control.acquire(
                        interlock_confirmed=payload.get("interlock_confirmed")
                    )
                }
            self._idle()
            try:
                return control.execute(
                    payload["session_key"], payload["operation"], payload.get("arguments")
                )
            except Exception:
                control.stop("teaching command failed; inspect state before recovery")
                raise
        if action == "spacemouse":
            return self._start_teleop(payload["robot_id"], payload["session_key"], payload["topic"])
        if not self.active_session:
            raise ValueError("create or select a capture session first")
        identity = self.active_session
        value = self.store.read(identity)
        if action == "capture":
            return self._submit("capture", lambda: self._capture(identity, payload["split"]))
        if action == "solve":
            return self._submit("solve", lambda: self._solve_job(identity))
        if action == "preview_replay":
            self._idle()
            state = fresh_state(self._robot(value["robot_id"]), self.mode)
            plan = self.store.replay_plan(
                identity,
                state,
                workspace_min=payload["workspace_min"],
                workspace_max=payload["workspace_max"],
                sample_ids=payload.get("sample_ids"),
            )
            self.preview = {"plan": plan, "created": time.monotonic()}
            return plan
        if action == "replay":
            return self._submit(
                "replay",
                lambda: self._replay(payload["session_key"], payload.get("setup_confirmed")),
            )
        raise ValueError("unknown calibration operation")

    def close(self):
        self.closed.set()
        self.cancel.set()
        for control in list(self.controls.values()):
            control.close()
        if self.teleop_thread:
            self.teleop_thread.join(timeout=3)
        if self.worker:
            self.worker.join(timeout=5)
        if self.thread:
            self.thread.join(timeout=3)
        if self.source:
            self.source.close()
        if self.devices:
            self.devices.close()
        if self.observation_publisher:
            self.node.destroy_publisher(self.observation_publisher)
        for client in self.clients.values():
            client.close()
