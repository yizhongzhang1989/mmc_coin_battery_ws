import copy
import json
from types import SimpleNamespace

import numpy as np
import pytest
from mmc_coin_battery_station.calibration.acquisition import AcquisitionFault, board_displacement
from mmc_coin_battery_station.calibration.current_capture import export_manifest, prepare_plan


def plan():
    pose = {"position": [0.3, 0, 0.05], "orientation": [0, 0, 0, 1]}
    return {
        "schema_version": 1,
        "purpose": "camera_calibration",
        "robot_namespace": "/test_robot",
        "workspace_min": [0.2, -0.1, 0.02],
        "workspace_max": [0.4, 0.1, 0.1],
        "start": pose,
        "frames": {},
        "speed_m_s": 0.001,
        "angular_speed_rad_s": 0.03,
        "overview_device": 0,
        "waypoints": [{"id": "p001", "pose": pose, "split": "fit"}],
        "motor_velocity_limit_rad_s": 0.15,
    }


def test_execution_requires_monitor_and_retains_explicit_splits():
    candidate = plan()
    assert prepare_plan(candidate, execute=True)["waypoints"][0]["split"] == "fit"
    candidate.pop("motor_velocity_limit_rad_s")
    with pytest.raises(ValueError, match="monitoring"):
        prepare_plan(candidate, execute=True)


def test_capture_requires_ros_namespace_and_never_requires_http_url():
    candidate = plan()
    assert "robot_url" not in prepare_plan(candidate)
    candidate.pop("robot_namespace")
    with pytest.raises(ValueError, match="robot_namespace"):
        prepare_plan(candidate, execute=True)


def test_capture_subscribes_to_three_ros_cameras_without_device_settings():
    candidate = plan()
    candidate.pop("overview_device")
    prepared = prepare_plan(candidate)
    assert set(prepared["camera_topics"]) == {"wrist", "fixed", "overview"}
    assert prepared["camera_mode"] == "hardware"
    candidate["camera_topics"] = {"wrist": "/only_one"}
    with pytest.raises(ValueError, match="three cameras"):
        prepare_plan(candidate)


def test_simulated_images_cannot_authorize_real_execution():
    candidate = plan()
    candidate["camera_mode"] = "sim"
    with pytest.raises(ValueError, match="hardware camera mode"):
        prepare_plan(candidate, execute=True)


@pytest.mark.parametrize(
    "change",
    [
        {"sampling_mode": "battery_transfer"},
        {"overview_capture": {"focus_absolute": 5}},
        {"wrist_decoder_threads": 1},
    ],
)
def test_unsupported_modes_and_controls_are_rejected(change):
    candidate = plan()
    candidate["overview_device"] = "test-camera"
    candidate.update(change)
    with pytest.raises(ValueError):
        prepare_plan(candidate)


def test_native_correspondences_allow_reordered_subsets():
    a = {
        "found": True,
        "corner_indices": [2, 7, 9, 12],
        "image_points": [[0, 0], [10, 0], [0, 10], [10, 10]],
    }
    b = {"found": True, "corner_indices": [9, 2, 7], "image_points": [[2, 10], [2, 0], [12, 0]]}
    assert board_displacement(a, b) == pytest.approx(2)
    invalid = copy.deepcopy(a)
    invalid["corner_indices"][1] = 2
    with pytest.raises(AcquisitionFault):
        board_displacement(invalid, b)


def test_unsafe_waypoint_id_is_rejected_before_hardware():
    candidate = plan()
    candidate["overview_device"] = "test-camera"
    candidate["waypoints"][0]["id"] = "../escape"
    with pytest.raises(ValueError, match="filename"):
        prepare_plan(candidate)


def test_manifest_uses_measured_pose_and_preserves_partial_failure(tmp_path):
    measured = np.eye(4)
    measured[0, 3] = 0.123
    sampler = SimpleNamespace(
        plan=plan(),
        directory=tmp_path,
        report={
            "status": "stopped",
            "samples": [
                {
                    "id": "p001",
                    "tcp_to_base": measured.tolist(),
                    "cameras": {"wrist": {"image": "p001.png"}},
                }
            ],
        },
    )
    manifest = export_manifest(sampler, SimpleNamespace(pattern_config={"pattern_id": "example"}))
    assert manifest["source_status"] == "stopped"
    assert manifest["views"][0]["end_to_base"][0][3] == 0.123
    assert json.loads((tmp_path / "calibration-manifest.json").read_text()) == manifest
