"""Site identity evidence retains strict failures and rejects incompatible occlusions."""

import copy
import json
from pathlib import Path

import cv2
import numpy as np
import pytest
from industry_cv import CameraCalibration
from mmc_coin_battery_station.calibration.marker_identity import (
    assess_marker_identity,
    make_marker_identity_reference,
)

TOOLKIT = (
    Path(__file__).resolve().parents[2]
    / "third_party/industry_cv/third_party/camera_calibration_toolkit"
)


@pytest.fixture
def scene():
    calibration = CameraCalibration(
        TOOLKIT,
        {
            "pattern_id": "grid_board",
            "parameters": {
                "width": 3,
                "height": 3,
                "marker_size": 0.02,
                "marker_spacing": 0.005,
                "dictionary_id": 20,
                "border_bits": 2,
            },
        },
    )
    image = calibration.pattern.grid_board.generateImage((700, 700), marginSize=70, borderBits=2)
    intrinsics = {
        "image_size": [700, 700],
        "camera_matrix": [[800.0, 0, 350], [0, 800, 350], [0, 0, 1]],
        "distortion_coefficients": [0.0] * 5,
        "accepted": False,
    }
    reference = make_marker_identity_reference(calibration, image, intrinsics, 4, camera_id="fixed")
    return calibration, image, intrinsics, reference


def assess(scene, **kwargs):
    calibration, image, intrinsics, reference = scene
    return assess_marker_identity(
        calibration, image, intrinsics, reference, camera_id="fixed", **kwargs
    )


def obscure_cell(image, row, col):
    y, x = 270 + row * 16, 270 + col * 16
    image[y : y + 8, x : x + 16] = 255 - image[y : y + 8, x : x + 16]


def test_complete_reference_and_local_partial_evidence_have_distinct_scope(scene):
    _, image, _, reference = scene
    strict = assess(scene)
    assert strict["status"] == "strict_code_match" and strict["identity_evidence_accepted"]
    assert strict["native_target_corners_observed"]
    before = copy.deepcopy(reference)
    for row, col in [(6, 6), (6, 7), (7, 6), (7, 7)]:
        obscure_cell(image, row, col)
    partial = assess(scene)
    assert partial["status"] == "partial_code_match" and partial["identity_evidence_accepted"]
    assert partial["inspection"]["known_data_cells"] == 32
    assert not partial["inspection"]["strict_decode"]["found"]
    assert not partial["native_target_corners_observed"]
    assert not partial["inspection"]["partial_identity_accepted"]
    for key in [
        "frame_freshness_verified",
        "physical_marker_centering_verified",
        "motion_authorized",
    ]:
        assert not partial[key]
    assert reference == before
    assert (
        partial["context"]["image_pixels_sha256"]
        != reference["evidence"]["context"]["image_pixels_sha256"]
    )
    json.dumps(partial, allow_nan=False)


def test_partial_code_cannot_create_its_own_frozen_reference(scene):
    calibration, image, intrinsics, _ = scene
    obscure_cell(image, 6, 6)
    with pytest.raises(ValueError, match="complete selected code"):
        make_marker_identity_reference(calibration, image, intrinsics, 4, camera_id="fixed")


@pytest.mark.parametrize(
    "bad",
    [
        "five_unknown",
        "confident_wrong_bit",
        "disconnected_border",
        "wide_border",
        "low_contrast",
        "rotation",
        "outside_board_code",
        "board_moved",
    ],
)
def test_adversarial_image_cannot_be_accepted_from_unique_candidate_alone(scene, bad):
    calibration, image, _, _ = scene
    if bad == "five_unknown":
        for row, col in [(5, 6), (6, 6), (6, 7), (7, 6), (7, 7)]:
            obscure_cell(image, row, col)
        failed_check = "data_coverage"
    elif bad == "confident_wrong_bit":
        image[302:318, 302:318] = 255 - image[302:318, 302:318]
        failed_check = "zero_mismatch"
    elif bad == "disconnected_border":
        image[270:286, 270:286] = 255
        image[414:430, 414:430] = 255
        failed_check = "compact_damage"
    elif bad == "wide_border":
        image[270:286, 270:414] = 255
        failed_check = "compact_damage"
    elif bad == "low_contrast":
        image[270:430, 270:430] = (image[270:430, 270:430] / 255 * 20 + 100).astype(np.uint8)
        failed_check = "known_cell_contrast"
    elif bad == "rotation":
        image[270:430, 270:430] = np.rot90(image[270:430, 270:430]).copy()
        failed_check = "frozen_identity_and_rotation"
    elif bad == "outside_board_code":
        image[270:430, 270:430] = cv2.aruco.generateImageMarker(
            calibration.pattern.aruco_dict, 30, 160, borderBits=2
        )
        # The native detector rejects this board before a projected code can
        # be evaluated. Do not discard that earlier geometry failure.
        failed_check = "detected points cannot be uniquely identified in native board geometry"
    else:
        image[:] = cv2.warpAffine(
            image, np.float64([[1, 0, 3], [0, 1, 0]]), (700, 700), borderValue=255
        )
        failed_check = "fixed_board_stable"
    result = assess(scene)
    assert result["status"] == "rejected" and not result["identity_evidence_accepted"]
    assert failed_check in result["rejection_reasons"]
    assert not result["motion_authorized"]


def test_single_displaced_support_corner_cannot_hide_in_stability_median(scene, monkeypatch):
    calibration, image, _, _ = scene
    observed = calibration.observe(image)
    observed["image_points"][0][0] += 3
    monkeypatch.setattr(calibration, "observe", lambda _: observed)
    result = assess(scene)
    assert result["proposal"]["board_pose"]["reprojection_rms_px"] < 1
    assert result["board_stability"]["median_displacement_px"] == 0
    assert "fixed_board_stable" in result["rejection_reasons"]


@pytest.mark.parametrize("bad", ["reference", "intrinsics", "camera", "resolution"])
def test_frozen_provenance_cannot_be_changed(scene, bad):
    calibration, image, intrinsics, reference = scene
    camera_id = "fixed"
    if bad == "reference":
        reference["evidence"]["marker_id"] = 5
    elif bad == "intrinsics":
        intrinsics["camera_matrix"][0][0] += 1
    elif bad == "camera":
        camera_id = "wrist"
    else:
        image = image[:-1]
    with pytest.raises(ValueError):
        assess_marker_identity(calibration, image, intrinsics, reference, camera_id=camera_id)


def test_empty_board_is_a_recorded_rejection(scene):
    scene[1][:] = 255
    result = assess(scene)
    assert result["status"] == "rejected" and result["rejection_reasons"]
    assert not result["identity_evidence_accepted"]
