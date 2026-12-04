"""Replay measured camera frames into a deterministic marker target proposal.

This offline entry has no robot client. The proposal is in board coordinates,
not the robot base; hardware execution remains a separate commissioning stage.
"""

import argparse
import hashlib
import json
import re
from pathlib import Path


def select_target(observations, board_center, required_cameras, target_camera):
    """Choose a complete common marker closest to board center, then lowest ID."""
    required_cameras = list(required_cameras)
    if not required_cameras or target_camera not in required_cameras:
        raise ValueError("target camera must belong to required cameras")
    if len(set(required_cameras)) != len(required_cameras):
        raise ValueError("duplicate required camera")
    patterns = {observations[c]["pattern_sha256"] for c in required_cameras}
    if len(patterns) != 1:
        raise ValueError("camera observations must use the same board geometry")
    markers = {c: {m["id"]: m for m in observations[c]["markers"]} for c in required_cameras}
    common = set.intersection(*(set(markers[c]) for c in required_cameras))
    if not common:
        return None
    # The full board defines the center; visibility does not move the selection origin.
    candidates = markers[target_camera]
    selected = min(
        common,
        key=lambda i: (
            round(
                sum((p - q) ** 2 for p, q in zip(candidates[i]["board_center_m"], board_center)),
                12,
            ),
            i,
        ),
    )
    return {
        "marker_id": selected,
        "board_point_m": candidates[selected]["board_center_m"],
        "frame": "board",
        "pixels_by_camera": {c: markers[c][selected]["center_px"] for c in required_cameras},
        "selection": "nearest_board_center_common_marker",
        "motion_authorized": False,
        "physical_contact_verified": False,
    }


def analyze(recipe, manifest_path, toolkit_root, output):
    import cv2
    import numpy as np
    from industry_cv import CameraCalibration

    if recipe.get("schema_version") != 1 or recipe.get("task") != "marker_center_touch":
        raise ValueError("unsupported marker touch recipe")
    if recipe.get("selection") != "nearest_board_center_common_marker":
        raise ValueError("unsupported target selection")
    cameras = recipe.get("production_cameras")
    if (
        not isinstance(cameras, dict)
        or not cameras
        or recipe.get("target_camera") not in cameras
        or any(
            not isinstance(name, str)
            or not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", name)
            or not isinstance(host, str)
            or not host.strip()
            for name, host in cameras.items()
        )
    ):
        raise ValueError("named production cameras and a matching target camera are required")
    manifest_path = Path(manifest_path).resolve()
    manifest_bytes = manifest_path.read_bytes()
    manifest = json.loads(manifest_bytes)
    if type(manifest.get("schema_version")) is not int or manifest["schema_version"] != 1:
        raise ValueError("unsupported image manifest schema")
    if manifest.get("mode") != "hardware":
        raise ValueError("measured hardware image manifest required; simulations are separate")
    calibration = CameraCalibration(toolkit_root, recipe["pattern"])
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    report = {
        "schema_version": 1,
        "status": "analyzing",
        "station_id": recipe["station_id"],
        "task": recipe["task"],
        "robot_id": recipe["robot_id"],
        "tool_id": recipe["tool_id"],
        "pattern_sha256": calibration.pattern_sha256,
        "corner_sequence": calibration.ordered_corners(),
        "manifest_sha256": hashlib.sha256(manifest_bytes).hexdigest(),
        "recipe_sha256": hashlib.sha256(json.dumps(recipe, sort_keys=True).encode()).hexdigest(),
        "cameras": {},
        "target": None,
        "motion_authorized": False,
        "physical_contact_verified": False,
        "scope": "offline image replay; frame age, camera mounting and robot transforms unverified",
    }
    try:
        observations = {}
        previews = {}
        for camera, expected_ip in cameras.items():
            entry = manifest["cameras"][camera]
            if entry["camera_ip"] != expected_ip:
                raise ValueError(f"camera identity mismatch: {camera}")
            path = (manifest_path.parent / entry["image"]).resolve()
            if not path.is_relative_to(manifest_path.parent):
                raise ValueError("image must stay within its capture directory")
            image_bytes = path.read_bytes()
            if hashlib.sha256(image_bytes).hexdigest() != entry["sha256"]:
                raise ValueError(f"image hash mismatch: {camera}")
            image = cv2.imdecode(np.frombuffer(image_bytes, dtype=np.uint8), cv2.IMREAD_COLOR)
            if image is None or list(image.shape[1::-1]) != entry["image_size"]:
                raise ValueError(f"image size mismatch: {camera}")
            observation = calibration.observe_marker_centers(image)
            observations[camera] = observation
            previews[camera] = image
            report["cameras"][camera] = {
                "camera_ip": expected_ip,
                "source_sha256": entry["sha256"],
                "received_at_unix": entry["received_at_unix"],
                "observation": observation,
            }
        corners = calibration.ordered_corners()["corners"]
        points = np.array([c["board_point_m"] for c in corners])
        center = (points.min(axis=0) + points.max(axis=0)) / 2
        report["target"] = select_target(
            observations, center, recipe["production_cameras"], recipe["target_camera"]
        )
        report["status"] = "candidate_only" if report["target"] else "no_common_marker"
        for camera, observation in observations.items():
            preview = previews[camera]
            for marker in observation["markers"]:
                selected = report["target"] and marker["id"] == report["target"]["marker_id"]
                color = (0, 0, 255) if selected else (0, 180, 0)
                point = tuple(np.rint(marker["center_px"]).astype(int))
                cv2.drawMarker(preview, point, color, cv2.MARKER_CROSS, 30, 2)
                cv2.putText(
                    preview, str(marker["id"]), point, cv2.FONT_HERSHEY_SIMPLEX, 1, color, 2
                )
            if not cv2.imwrite(str(output / f"{camera}.jpg"), preview):
                raise OSError("cannot write observation preview")
    except BaseException as exc:
        report.update(status="failed", error=f"{type(exc).__name__}: {exc}")
        raise
    finally:
        (output / "report.json").write_text(json.dumps(report, indent=2, allow_nan=False))
    return report


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--recipe", required=True)
    parser.add_argument("--manifest", required=True)
    parser.add_argument("--dependencies", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    from station_runtime.dependencies import resolve

    dependency_file = Path(args.dependencies).resolve()
    registry = json.loads(dependency_file.read_text())
    vision = next(d for d in registry["dependencies"] if d["name"] == "industry_cv")
    toolkit = (
        resolve(vision, dependency_file.parent.parent) / "third_party/camera_calibration_toolkit"
    )
    report = analyze(json.loads(Path(args.recipe).read_text()), args.manifest, toolkit, args.output)
    print(json.dumps({"status": report["status"], "target": report["target"]}, allow_nan=False))
    return 0 if report["target"] else 2


if __name__ == "__main__":
    raise SystemExit(main())
