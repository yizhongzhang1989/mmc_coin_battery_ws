import hashlib
import json
from pathlib import Path

import cv2
import pytest
from industry_cv import CameraCalibration
from mmc_coin_battery_station.calibration.marker_target import analyze

TOOLKIT = (
    Path(__file__).resolve().parents[2]
    / "third_party/industry_cv/third_party/camera_calibration_toolkit"
)


def test_image_replay_preserves_identity_and_refuses_tampering(tmp_path):
    pattern = {
        "pattern_id": "grid_board",
        "parameters": {"width": 3, "height": 2, "marker_size": 0.02, "marker_spacing": 0.005},
    }
    cal = CameraCalibration(TOOLKIT, pattern)
    pixels = cal.pattern.grid_board.generateImage((900, 600), marginSize=40)
    image = tmp_path / "frame.png"
    assert cv2.imwrite(str(image), pixels)
    recipe = {
        "schema_version": 1,
        "station_id": "test",
        "task": "marker_center_touch",
        "robot_id": "robot",
        "tool_id": "tool",
        "selection": "nearest_board_center_common_marker",
        "pattern": pattern,
        "production_cameras": {"overhead": "test-camera"},
        "target_camera": "overhead",
    }
    manifest = {
        "schema_version": 1,
        "mode": "hardware",
        "cameras": {
            "overhead": {
                "camera_ip": "test-camera",
                "image": image.name,
                "image_size": [900, 600],
                "sha256": hashlib.sha256(image.read_bytes()).hexdigest(),
                "received_at_unix": 1,
            }
        },
    }
    path = tmp_path / "manifest.json"
    path.write_text(json.dumps(manifest))
    report = analyze(recipe, path, TOOLKIT, tmp_path / "result")
    assert report["status"] == "candidate_only" and report["target"]["marker_id"] == 1
    assert not report["motion_authorized"]
    assert (tmp_path / "result/overhead.jpg").is_file()
    with pytest.raises(FileExistsError):
        analyze(recipe, path, TOOLKIT, tmp_path / "result")
    manifest["cameras"]["overhead"]["sha256"] = "wrong"
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="hash mismatch"):
        analyze(recipe, path, TOOLKIT, tmp_path / "failed")
    assert json.loads((tmp_path / "failed/report.json").read_text())["status"] == "failed"
    manifest["mode"] = "sim"
    path.write_text(json.dumps(manifest))
    with pytest.raises(ValueError, match="simulations are separate"):
        analyze(recipe, path, TOOLKIT, tmp_path / "sim")
    assert not (tmp_path / "sim").exists()
