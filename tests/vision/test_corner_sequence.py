"""Frozen native board order is checked before the station opens hardware."""

import copy
import hashlib
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from industry_cv import CameraCalibration
from mmc_coin_battery_station.calibration.corner_alignment import load_corner_inputs
from mmc_coin_battery_station.calibration.current_capture import prepare_plan

TOOLKIT = (
    Path(__file__).resolve().parents[2]
    / "third_party/industry_cv/third_party/camera_calibration_toolkit"
)


@pytest.mark.parametrize(
    "pattern",
    [
        {
            "pattern_id": "standard_chessboard",
            "parameters": {"width": 5, "height": 4, "square_size": 0.02},
        },
        {
            "pattern_id": "charuco_board",
            "parameters": {"width": 5, "height": 4, "square_size": 0.02, "marker_size": 0.01},
        },
        {
            "pattern_id": "grid_board",
            "parameters": {"width": 3, "height": 2, "marker_size": 0.02, "marker_spacing": 0.005},
        },
    ],
)
def test_complete_schedule_follows_native_order_for_each_board(tmp_path, pattern):
    sequence = CameraCalibration(TOOLKIT, pattern).ordered_corners()
    pose = {"position": [0.3, 0, 0.05], "orientation": [1, 0, 0, 0]}
    contact = {
        "image_size": [1280, 720],
        "moving_roi": [604, 491, 654, 525],
        "fixed_roi": [590, 625, 675, 710],
        "stroke_m": 0.008,
        "speed_m_s": 0.001,
        "trigger_px": 2.5,
        "ceiling_px": 8,
        "approach_mode": "tool_axis",
    }

    def file(name, data):
        path = tmp_path / name
        path.write_text(json.dumps(data))
        return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}

    camera = file(
        "camera.json",
        {
            "frames": {},
            "pattern_sha256": sequence["pattern_sha256"],
            "hand_eye": {"cam2end_matrix": np.eye(4).tolist()},
            "wrist_intrinsics": {"image_size": [1280, 720]},
        },
    )
    candidate = file(
        "tip.json",
        {
            "frames": {},
            "camera_solution_sha256": camera["sha256"],
            "tracking_geometry": {
                **{k: contact[k] for k in ["image_size", "moving_roi", "fixed_roi"]},
                "resampling": "linear",
            },
            "spring_contact_model": {"tip_camera_m": [0, 0, 0.1], "contact_axis_camera": [0, 0, 1]},
        },
    )
    reference = file(
        "corners.json", {"pattern_sha256": sequence["pattern_sha256"], "corner_sequence": sequence}
    )
    mask = file("mask.json", {"image_size": [1280, 720], "rectangles": []})
    free = tmp_path / "free.png"
    assert cv2.imwrite(str(free), np.zeros((720, 1280, 3), np.uint8))
    plan = {
        "schema_version": 1,
        "purpose": "camera_calibration",
        "robot_namespace": "/test_robot",
        "sampling_mode": "corner_contact",
        "workspace_min": [0.2, -0.1, 0.02],
        "workspace_max": [0.4, 0.1, 0.1],
        "speed_m_s": 0.001,
        "angular_speed_rad_s": 0.03,
        "start": pose,
        "frames": {},
        "overview_device": 0,
        "motor_velocity_limit_rad_s": 0.15,
        "contact": contact,
        "waypoints": [
            {
                "id": f"corner-{i}",
                "pose": copy.deepcopy(pose),
                "native_corner_index": i,
                "split": "validation",
            }
            for i in range(len(sequence["corners"]))
        ],
        "corner_alignment": {
            "camera_solution": camera,
            "contact_solution": candidate,
            "target_reference": reference,
            "mask": mask,
            "free_reference": {
                "path": str(free),
                "sha256": hashlib.sha256(free.read_bytes()).hexdigest(),
            },
            "native_corner_index": 0,
            "require_complete_sequence": True,
            "gain": 0.5,
            "step_limit_m": 0.00075,
            "total_limit_m": 0.006,
            "error_limit_m": 0.004,
            "tolerance_m": 0.0002,
            "minimum_gap_m": 0.0015,
            "maximum_gap_m": 0.007,
            "iterations": 12,
        },
    }
    prepare_plan(plan, execute=True)
    np.testing.assert_array_equal(
        load_corner_inputs(plan)[3], sequence["corners"][0]["board_point_m"]
    )
    for waypoints in [plan["waypoints"][::-1], plan["waypoints"][:-1]]:
        changed = copy.deepcopy(plan)
        changed["waypoints"] = waypoints
        with pytest.raises(ValueError, match="every native corner in order"):
            prepare_plan(changed, execute=True)
    changed = copy.deepcopy(plan)
    changed["waypoints"][-1]["native_corner_index"] = 99999
    with pytest.raises(ValueError, match="identity"):
        prepare_plan(changed, execute=True)
