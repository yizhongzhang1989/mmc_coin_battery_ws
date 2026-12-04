"""Persistent calibration observations and native reports; no robot commands."""

import copy
import hashlib
import json
import re
import threading
import time
import uuid
from pathlib import Path

ID = re.compile(r"[A-Za-z0-9_-]{1,80}\Z")


def atomic_json(path, value):
    temporary = path.with_suffix(".tmp")
    temporary.write_text(json.dumps(value, ensure_ascii=False, indent=2, allow_nan=False))
    temporary.replace(path)


def safe_child(root, name):
    root = Path(root).resolve()
    candidate = (root / name).resolve()
    if not candidate.is_relative_to(root) or candidate == root:
        raise ValueError("path must stay inside the selected artifact directory")
    return candidate


class CalibrationSessions:
    """Immutable session configuration, append-only views, explicit fit/validation split."""

    def __init__(self, root, toolkit_root, mode):
        if mode not in {"sim", "hardware"}:
            raise ValueError("explicit acquisition mode required")
        self.root = Path(root).resolve() / mode
        self.toolkit_root, self.mode = Path(toolkit_root).resolve(), mode
        self.lock = threading.RLock()

    def directory(self, identity):
        if not isinstance(identity, str) or not ID.fullmatch(identity):
            raise ValueError("invalid session identity")
        return safe_child(self.root, identity)

    def read(self, identity):
        with self.lock:
            value = json.loads((self.directory(identity) / "session.json").read_text())
            if value["schema_version"] != 1 or value["acquisition_mode"] != self.mode:
                raise ValueError("session format or acquisition mode mismatch")
            return value

    def list(self):
        result = []
        for path in sorted(self.root.glob("*/session.json"), reverse=True):
            try:
                value = self.read(path.parent.name)
                result.append({k: v for k, v in value.items() if k != "samples"})
            except (OSError, ValueError, KeyError):
                # Broken records remain on disk; they do not become selectable sessions.
                continue
        return result

    def create(
        self,
        *,
        robot_id,
        camera_id,
        pattern,
        calibration_mode,
        frames,
        name="",
        board_frame="board",
        setup_id="setup",
    ):
        from industry_cv import CameraCalibration

        if calibration_mode not in {"intrinsic", "eye_in_hand", "eye_to_hand"}:
            raise ValueError("unsupported calibration mode")
        if not all(
            isinstance(v, str) and ID.fullmatch(v)
            for v in (robot_id, camera_id, board_frame, setup_id)
        ):
            raise ValueError("select a declared robot and camera")
        if not isinstance(name, str) or len(name) > 120:
            raise ValueError("session name is too long")
        workflow = CameraCalibration(self.toolkit_root, pattern)
        identity = time.strftime("%Y%m%d_%H%M%S") + "_" + uuid.uuid4().hex[:12]
        value = dict(
            schema_version=1,
            id=identity,
            name=name or identity,
            created_unix=time.time(),
            acquisition_mode=self.mode,
            robot_id=robot_id,
            camera_id=camera_id,
            calibration_mode=calibration_mode,
            board_frame=board_frame,
            setup_id=setup_id,
            pattern=workflow.pattern_config,
            pattern_sha256=workflow.pattern_sha256,
            frames=copy.deepcopy(frames),
            samples=[],
            sample_count=0,
            solutions=[],
            events=[],
        )
        with self.lock:
            directory = self.directory(identity)
            directory.mkdir(parents=True, exist_ok=False)
            atomic_json(directory / "session.json", value)
        return value

    def event(self, identity, kind, details):
        with self.lock:
            value = self.read(identity)
            value["events"].append(dict(time_unix=time.time(), kind=kind, details=details))
            atomic_json(self.directory(identity) / "session.json", value)

    def append(self, identity, *, image, before, after, observation, timestamp, split, source=None):
        """Persist an actually observed static pose; never count repeated image bytes twice."""
        import cv2
        import numpy as np
        from robot_application_toolkit.tool_geometry import pose_matrix

        from .acquisition import pose_distance

        if split not in {"fit", "validation"}:
            raise ValueError("select fit or validation before capture")
        if not observation.get("found") or observation.get("count", 0) < 16:
            raise ValueError("need at least 16 detected board corners")
        if not np.isfinite(timestamp) or not 0 <= time.time() - timestamp <= 1:
            raise ValueError("image is stale or has an invalid source timestamp")
        for state in (before, after):
            backend = "sim" if state.get("backend") == "simulation" else state.get("backend")
            if (
                backend != self.mode
                or not state.get("connected")
                or state.get("errors")
                or state.get("mode") not in {"idle", "disabled"}
                or not 0 <= state.get("feedback_age", float("inf")) < 0.2
                or not state.get("velocities")
                or not np.isfinite(state["velocities"]).all()
                or max(abs(v) for v in state["velocities"]) > 0.02
            ):
                raise ValueError("fresh stationary robot feedback required")
        delta, angle = pose_distance(before["tcp_pose"], after["tcp_pose"])
        if delta > 0.0003 or angle > 0.003:
            raise ValueError("robot moved during capture")
        ok, encoded = cv2.imencode(".png", image)
        if not ok:
            raise OSError("image encoding failed")
        digest = hashlib.sha256(encoded.tobytes()).hexdigest()
        with self.lock:
            value = self.read(identity)
            if any(state["frames"] != value["frames"] for state in (before, after)):
                raise ValueError("robot coordinate configuration changed")
            if observation.get("pattern_sha256") != value["pattern_sha256"]:
                raise ValueError("board configuration changed")
            if any(s["image_sha256"] == digest for s in value["samples"]):
                raise ValueError("duplicate image is not an independent calibration view")
            if value["calibration_mode"] != "intrinsic":
                for sample in value["samples"]:
                    distance, rotation = pose_distance(
                        sample["after"]["tcp_pose"], after["tcp_pose"]
                    )
                    if distance < 0.002 and rotation < 0.01:
                        raise ValueError(
                            "move to a distinct pose before another hand-eye observation"
                        )
            sample_id = "view_" + uuid.uuid4().hex[:12]
            sample = dict(
                id=sample_id,
                split=split,
                image=sample_id + ".png",
                image_sha256=digest,
                image_size=[int(image.shape[1]), int(image.shape[0])],
                timestamp=timestamp,
                timestamp_scope="host image receipt; not a synchronized exposure timestamp",
                observation=copy.deepcopy(observation),
                before=copy.deepcopy(before),
                after=copy.deepcopy(after),
                end_to_base=pose_matrix(after["tcp_pose"]).tolist(),
                source=source,
            )
            # A crash can leave an orphan PNG, never a successful entry with no image.
            (self.directory(identity) / sample["image"]).write_bytes(encoded.tobytes())
            value["samples"].append(sample)
            value["sample_count"] = len(value["samples"])
            atomic_json(self.directory(identity) / "session.json", value)
            return sample

    def solve(self, identity):
        from industry_cv import CalibrationView, CameraCalibration

        snapshot = self.read(identity)
        samples = snapshot["samples"]
        if sum(s["split"] == "fit" for s in samples) < 30:
            raise ValueError("need at least 30 fitting views")
        if sum(s["split"] == "validation" for s in samples) < 6:
            raise ValueError("need at least 6 independent validation views")
        directory = self.directory(identity)
        for sample in samples:
            path = safe_child(directory, sample["image"])
            if hashlib.sha256(path.read_bytes()).hexdigest() != sample["image_sha256"]:
                raise ValueError("recorded image changed after capture")
        workflow = CameraCalibration(self.toolkit_root, snapshot["pattern"])
        solution_id = "solution_" + uuid.uuid4().hex[:12]
        output = directory / solution_id
        self.event(identity, "solve_started", {"id": solution_id, "samples": len(samples)})
        try:
            result = workflow.run(
                [
                    CalibrationView(s["id"], directory / s["image"], s["split"], s["end_to_base"])
                    for s in samples
                ],
                output,
                mode=snapshot["calibration_mode"],
                minimum_fit_views=30,
            )
        except Exception as exc:
            self.event(identity, "solve_failed", {"id": solution_id, "error": str(exc)})
            raise
        # The workflow writes JSON with converted NumPy values and original report links.
        result = json.loads((output / "workflow.json").read_text())
        with self.lock:
            value = self.read(identity)
            value["solutions"].append(
                {"id": solution_id, "status": result["status"], "accepted": False}
            )
            atomic_json(directory / "session.json", value)
        return {"id": solution_id, **result}

    def solution(self, identity, solution_id=None):
        value = self.read(identity)
        if not value["solutions"]:
            return None
        solution_id = solution_id or value["solutions"][-1]["id"]
        if solution_id not in {s["id"] for s in value["solutions"]}:
            raise ValueError("unknown calibration solution")
        result = json.loads(
            (safe_child(self.directory(identity), solution_id) / "workflow.json").read_text()
        )
        return {"id": solution_id, **result}

    def replay_plan(self, identity, state, *, workspace_min, workspace_max, sample_ids=None):
        """Freeze measured Cartesian targets and starting state for explicit review."""
        import numpy as np

        snapshot = self.read(identity)
        bounds = np.asarray([workspace_min, workspace_max], dtype=float)
        if (
            bounds.shape != (2, 3)
            or not np.isfinite(bounds).all()
            or np.any(bounds[0] >= bounds[1])
        ):
            raise ValueError("provide finite workspace bounds in metres")
        if state["frames"] != snapshot["frames"] or state["mode"] != "idle":
            raise ValueError("replay requires unchanged frames and an idle robot")
        samples = snapshot["samples"]
        if sample_ids is not None:
            if not isinstance(sample_ids, list) or len(set(sample_ids)) != len(sample_ids):
                raise ValueError("sample selection must contain distinct identities")
            by_id = {s["id"]: s for s in samples}
            if any(key not in by_id for key in sample_ids):
                raise ValueError("unknown recorded pose")
            samples = [by_id[key] for key in sample_ids]
        if not samples:
            raise ValueError("no recorded poses to replay")
        for pose in [state["tcp_pose"], *(s["after"]["tcp_pose"] for s in samples)]:
            if np.any(np.asarray(pose["position"]) < bounds[0]) or np.any(
                np.asarray(pose["position"]) > bounds[1]
            ):
                raise ValueError("recorded pose or starting pose outside workspace")
        return dict(
            id="replay_" + uuid.uuid4().hex[:12],
            source_session=identity,
            start=copy.deepcopy(state["tcp_pose"]),
            frames=snapshot["frames"],
            workspace_min=bounds[0].tolist(),
            workspace_max=bounds[1].tolist(),
            speed_m_s=0.01,
            angular_speed_rad_s=0.08,
            waypoints=[
                dict(id=s["id"], pose=s["after"]["tcp_pose"], split=s["split"]) for s in samples
            ],
            trajectory_scope="TCP segments in configured bounds; collision clearance requires operator confirmation",
        )
