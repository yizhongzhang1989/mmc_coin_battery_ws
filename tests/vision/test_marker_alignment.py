"""Marker contact proposals retain frozen geometry and stop on lost top-view identity."""

import copy
import hashlib
import json
from pathlib import Path
from types import SimpleNamespace

import cv2
import numpy as np
import pytest
from industry_cv import CameraCalibration
from mmc_coin_battery_station.calibration.acquisition import AcquisitionFault, Sampler
from mmc_coin_battery_station.calibration.corner_alignment import (
    CornerAlignmentSampler,
    checked_marker_board,
    load_corner_inputs,
    marker_center_reference,
    require_marker_visible,
)
from mmc_coin_battery_station.calibration.current_capture import prepare_plan
from mmc_coin_battery_station.calibration.marker_target import analyze

TOOLKIT = (
    Path(__file__).resolve().parents[2]
    / "third_party/industry_cv/third_party/camera_calibration_toolkit"
)


@pytest.fixture
def marker_plan(tmp_path):
    pattern = {
        "pattern_id": "grid_board",
        "parameters": {"width": 3, "height": 2, "marker_size": 0.02, "marker_spacing": 0.005},
    }
    cal = CameraCalibration(TOOLKIT, pattern)
    image = tmp_path / "frame.png"
    assert cv2.imwrite(str(image), cal.pattern.grid_board.generateImage((1280, 720), marginSize=40))
    entry = {
        "image": image.name,
        "image_size": [1280, 720],
        "sha256": hashlib.sha256(image.read_bytes()).hexdigest(),
        "received_at_unix": 1,
    }
    manifest = {
        "schema_version": 1,
        "mode": "hardware",
        "cameras": {role: {**entry, "camera_ip": role} for role in ["wrist", "fixed"]},
    }
    manifest_file = tmp_path / "manifest.json"
    manifest_file.write_text(json.dumps(manifest))
    recipe = {
        "schema_version": 1,
        "task": "marker_center_touch",
        "station_id": "test",
        "robot_id": "robot",
        "tool_id": "suction",
        "production_cameras": {"wrist": "wrist", "fixed": "fixed"},
        "target_camera": "fixed",
        "selection": "nearest_board_center_common_marker",
        "pattern": pattern,
    }
    reference = analyze(recipe, manifest_file, TOOLKIT, tmp_path / "target")
    assert reference["target"]["marker_id"] == 1

    def file(name, data):
        path = tmp_path / name
        path.write_text(json.dumps(data))
        return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}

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
    camera = file(
        "camera.json",
        {
            "frames": {},
            "pattern_sha256": reference["pattern_sha256"],
            "hand_eye": {"cam2end_matrix": np.eye(4).tolist()},
            "wrist_intrinsics": {"image_size": [1280, 720]},
        },
    )
    candidate = file(
        "contact.json",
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
    plan = {
        "schema_version": 1,
        "purpose": "camera_calibration",
        "sampling_mode": "marker_contact",
        "robot_namespace": "/test",
        "workspace_min": [0.2, -0.1, 0.02],
        "workspace_max": [0.4, 0.1, 0.1],
        "speed_m_s": 0.001,
        "angular_speed_rad_s": 0.03,
        "start": pose,
        "frames": {},
        "overview_device": "test-overview",
        "contact": contact,
        "motor_velocity_limit_rad_s": 0.15,
        "waypoints": [{"id": "marker-1", "pose": pose, "split": "validation"}],
        "corner_alignment": {
            "native_marker_id": 1,
            "camera_solution": camera,
            "contact_solution": candidate,
            "mask": file("mask.json", {"image_size": [1280, 720], "rectangles": []}),
            "target_reference": file("reference.json", reference),
            "free_reference": {"path": str(image), "sha256": entry["sha256"]},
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
    return SimpleNamespace(plan=plan, reference=reference, calibration=cal)


def test_marker_contact_uses_native_center_and_keeps_real_execution_guards(marker_plan):
    plan, ref = marker_plan.plan, marker_plan.reference
    assert prepare_plan(plan, execute=True)["sampling_mode"] == "marker_contact"
    np.testing.assert_allclose(load_corner_inputs(plan)[3], [0.035, 0.01, 0], atol=1e-8)
    assert not ref["physical_contact_verified"]
    for key in ["motor_velocity_limit_rad_s"]:
        changed = copy.deepcopy(plan)
        changed.pop(key)
        with pytest.raises(ValueError, match="monitoring"):
            prepare_plan(changed, execute=True)
    changed = copy.deepcopy(plan)
    changed["camera_mode"] = "sim"
    with pytest.raises(ValueError, match="hardware camera mode"):
        prepare_plan(changed, execute=True)


@pytest.mark.parametrize("bad", ["center", "id", "partial", "geometry"])
def test_bad_frozen_reference_cannot_select_another_target(marker_plan, bad):
    ref = copy.deepcopy(marker_plan.reference)
    if bad == "center":
        ref["target"]["board_point_m"][0] += 0.001
    if bad == "id":
        ref["target"]["marker_id"] = 2
    if bad == "partial":
        ref["cameras"]["fixed"]["observation"]["corner_indices"].remove(4)
    if bad == "geometry":
        ref["cameras"]["fixed"]["observation"]["object_points_m"][4][0] += 0.001
    with pytest.raises(ValueError):
        marker_center_reference(ref, 1)


@pytest.mark.parametrize("bad", ["missing", "size", "pattern"])
def test_lost_top_view_target_stops_before_correction_or_probe(marker_plan, monkeypatch, bad):
    plan, ref = marker_plan.plan, marker_plan.reference
    observed = copy.deepcopy(ref["cameras"]["fixed"]["observation"])
    if bad == "missing":
        observed["corner_indices"].remove(4)
    if bad == "size":
        observed["image_size"][0] += 1
    if bad == "pattern":
        observed["pattern_sha256"] = "different-board"
    recorder = CornerAlignmentSampler.__new__(CornerAlignmentSampler)
    recorder.plan = plan
    recorder.camera = {"pattern_sha256": ref["pattern_sha256"], "wrist_intrinsics": {}}
    recorder.candidate = {"spring_contact_model": {}}
    recorder.marker_reference = ref
    recorder.free_reference = None
    recorder.report = {"samples": []}
    recorder.state = lambda: {"tcp_pose": plan["start"]}
    recorder.snapshot = lambda *a: None

    def capture(self, *args):
        self.report["samples"].append({"cameras": {"fixed": {"observation": observed}}})

    monkeypatch.setattr(Sampler, "capture", capture)
    # No move/probe method is supplied: rejection must precede all motion code.
    with pytest.raises(AcquisitionFault, match="selected marker"):
        recorder.capture(plan["waypoints"][0])
    assert not recorder.alignment_active


def test_visible_marker_and_ambiguous_plan_identity(marker_plan):
    ref, plan = marker_plan.reference, marker_plan.plan
    require_marker_visible(
        ref["cameras"]["fixed"]["observation"], 1, ref["pattern_sha256"], [1280, 720]
    )
    changed = copy.deepcopy(plan)
    changed["corner_alignment"]["native_corner_index"] = 4
    with pytest.raises(ValueError, match="without corner selection"):
        prepare_plan(changed)
    changed = copy.deepcopy(plan)
    changed["waypoints"][0]["native_marker_id"] = 2
    with pytest.raises(ValueError, match="cannot override"):
        prepare_plan(changed)


def test_current_native_board_is_checked_before_runtime(marker_plan):
    plan, cal = marker_plan.plan, marker_plan.calibration
    assert checked_marker_board(plan, cal) == marker_plan.reference
    geometry = copy.deepcopy(marker_plan.reference["corner_sequence"])
    geometry["corners"][0]["board_point_m"][0] += 0.001
    changed = SimpleNamespace(ordered_corners=lambda: geometry)
    with pytest.raises(ValueError, match="current native board geometry"):
        checked_marker_board(plan, changed)
