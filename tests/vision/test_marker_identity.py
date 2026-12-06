"""Site identity evidence retains strict failures and rejects incompatible occlusions."""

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
from mmc_coin_battery_station.calibration.contact import ContactSampler
from mmc_coin_battery_station.calibration.corner_alignment import (
    CornerAlignmentSampler,
    checked_marker_board,
    checked_marker_identity_inputs,
)
from mmc_coin_battery_station.calibration.marker_identity import (
    CORNER_POLICY,
    assess_marker_identity,
    make_marker_identity_reference,
)
from mmc_coin_battery_station.calibration.marker_identity_runtime import MarkerIdentityRuntime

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


@pytest.mark.parametrize(
    "corner,origin",
    [
        ("top_left", (0, 0)),
        ("top_right", (0, 6)),
        ("bottom_left", (6, 0)),
        ("bottom_right", (6, 6)),
    ],
)
def test_explicit_corner_accepts_four_erased_data_cells_and_twelve_border_cells(
    scene, corner, origin
):
    calibration, image, intrinsics, original = scene
    reference = make_marker_identity_reference(
        calibration,
        image,
        intrinsics,
        4,
        camera_id="fixed",
        policy=CORNER_POLICY,
        occlusion_corner=corner,
    )
    frozen = copy.deepcopy(reference)
    for row in range(origin[0], origin[0] + 4):
        for col in range(origin[1], origin[1] + 4):
            obscure_cell(image, row, col)
    result = assess_marker_identity(calibration, image, intrinsics, reference, camera_id="fixed")
    assert result["status"] == "partial_code_match"
    assert result["inspection"]["known_data_cells"] == 32
    assert result["inspection"]["candidate_margin_bits"] >= 7
    assert len(result["damage"]["cells"]) == 16 and result["damage"]["within_declared_corner"]
    assert not result["inspection"]["strict_decode"]["found"]
    assert not result["native_target_corners_observed"] and not result["motion_authorized"]
    assert reference == frozen
    result["parameters"]["damage_window_cells"][0] = 99
    assert reference == frozen
    legacy = assess_marker_identity(calibration, image, intrinsics, original, camera_id="fixed")
    assert legacy["status"] == "rejected" and "compact_damage" in legacy["rejection_reasons"]


@pytest.mark.parametrize(
    "bad",
    [
        "wrong_corner",
        "shifted_window",
        "five_data_cells",
        "confident_wrong_inside_window",
        "confident_wrong_outside_window",
        "rotation",
        "board_moved",
    ],
)
def test_corner_window_never_masks_bits_or_follows_a_changed_occluder(scene, bad):
    calibration, image, intrinsics, _ = scene
    reference = make_marker_identity_reference(
        calibration,
        image,
        intrinsics,
        4,
        camera_id="fixed",
        policy=CORNER_POLICY,
        occlusion_corner="bottom_right",
    )
    if bad == "wrong_corner":
        obscure_cell(image, 0, 0)
        failed_check = "declared_corner"
    elif bad == "shifted_window":
        for row, col in [(5, 8), (6, 8)]:
            obscure_cell(image, row, col)
        failed_check = "declared_corner"
    elif bad == "five_data_cells":
        for row, col in [(5, 6), (6, 6), (6, 7), (7, 6), (7, 7)]:
            obscure_cell(image, row, col)
        failed_check = "data_coverage"
    elif bad.startswith("confident_wrong"):
        row, col = (6, 6) if bad.endswith("inside_window") else (2, 2)
        y, x = 270 + row * 16, 270 + col * 16
        image[y : y + 16, x : x + 16] = 255 - image[y : y + 16, x : x + 16]
        failed_check = "zero_mismatch"
    elif bad == "rotation":
        image[270:430, 270:430] = np.rot90(image[270:430, 270:430]).copy()
        failed_check = "frozen_identity_and_rotation"
    else:
        image[:] = cv2.warpAffine(
            image, np.float64([[1, 0, 3], [0, 1, 0]]), (700, 700), borderValue=255
        )
        failed_check = "fixed_board_stable"
    result = assess_marker_identity(calibration, image, intrinsics, reference, camera_id="fixed")
    assert result["status"] == "rejected" and failed_check in result["rejection_reasons"]
    assert not result["motion_authorized"]


@pytest.mark.parametrize(
    "policy,corner",
    [
        (CORNER_POLICY, None),
        (CORNER_POLICY, "nearest"),
        (CORNER_POLICY, [6, 6]),
        ("april36h11_partial_cells_v1", "bottom_right"),
        ("unrecognized", "bottom_right"),
        ("april36h11_corner_occlusion_v2", "bottom_right"),
    ],
)
def test_corner_policy_cannot_be_implicitly_selected_or_relocated(scene, policy, corner):
    calibration, image, intrinsics, _ = scene
    with pytest.raises(ValueError, match="corner selection"):
        make_marker_identity_reference(
            calibration,
            image,
            intrinsics,
            4,
            camera_id="fixed",
            policy=policy,
            occlusion_corner=corner,
        )


def test_corner_policy_still_requires_a_complete_reference_and_frozen_window(scene):
    calibration, image, intrinsics, _ = scene
    reference = make_marker_identity_reference(
        calibration,
        image,
        intrinsics,
        4,
        camera_id="fixed",
        policy=CORNER_POLICY,
        occlusion_corner="bottom_right",
    )
    obscure_cell(image, 9, 9)
    with pytest.raises(ValueError, match="complete selected code"):
        make_marker_identity_reference(
            calibration,
            image,
            intrinsics,
            4,
            camera_id="fixed",
            policy=CORNER_POLICY,
            occlusion_corner="bottom_right",
        )
    reference["evidence"]["parameters"]["damage_window_cells"][0] = 5
    # Rehashing an edited envelope does not turn it into a supported policy.
    evidence = reference["evidence"]
    reference["sha256"] = hashlib.sha256(
        json.dumps(evidence, sort_keys=True, allow_nan=False, separators=(",", ":")).encode()
    ).hexdigest()
    with pytest.raises(ValueError, match="reference or camera context changed"):
        assess_marker_identity(calibration, image, intrinsics, reference, camera_id="fixed")


def test_corner_window_does_not_treat_reliability_mask_as_an_occluder_segmentation(scene):
    calibration, image, intrinsics, _ = scene
    reference = make_marker_identity_reference(
        calibration,
        image,
        intrinsics,
        4,
        camera_id="fixed",
        policy=CORNER_POLICY,
        occlusion_corner="bottom_right",
    )
    for row, col in [(6, 6), (9, 9)]:
        obscure_cell(image, row, col)
    result = assess_marker_identity(calibration, image, intrinsics, reference, camera_id="fixed")
    assert result["status"] == "partial_code_match"
    assert not result["damage"]["observed_damage_connected"]
    assert result["damage"]["within_declared_corner"]
    assert result["inspection"]["known_data_cells"] == 35
    assert result["inspection"]["minimum_mismatch_count"] == 0
    assert not result["motion_authorized"] and not result["physical_marker_centering_verified"]


@pytest.fixture
def runtime_scene(scene, tmp_path, monkeypatch):
    calibration, image, intrinsics, _ = scene
    source = {
        "image_topic": "/test/cameras/fixed/image_raw",
        "health_topic": "/test/components/fixed/health",
        "mode": "hardware",
    }
    reference = make_marker_identity_reference(
        calibration, image, intrinsics, 4, camera_id=source["image_topic"]
    )

    def file(name, data):
        path = tmp_path / name
        path.write_text(json.dumps(data))
        return {"path": str(path), "sha256": hashlib.sha256(path.read_bytes()).hexdigest()}

    sequence = calibration.ordered_corners()
    target = {
        "task": "marker_center_touch",
        "status": "candidate_only",
        "pattern_sha256": calibration.pattern_sha256,
        "corner_sequence": sequence,
        "target": {"marker_id": 4, "frame": "board", "board_point_m": [0.035, 0.035, 0]},
        "cameras": {
            role: {"observation": calibration.observe(image)} for role in ["wrist", "fixed"]
        },
    }
    plan = {
        "sampling_mode": "marker_contact",
        "camera_mode": "hardware",
        "camera_topics": {"fixed": source["image_topic"]},
        "camera_health_topics": {"fixed": source["health_topic"]},
        "corner_alignment": {
            "native_marker_id": 4,
            "target_reference": file("target.json", target),
            "marker_identity": {
                "reference": file("identity.json", reference),
                "intrinsics": file("intrinsics.json", intrinsics),
                "image_topic": source["image_topic"],
                "health_topic": source["health_topic"],
            },
        },
    }
    inputs = checked_marker_identity_inputs(plan, target)
    gate = MarkerIdentityRuntime(calibration, inputs, 4)
    for row, col in [(6, 6), (6, 7), (7, 6), (7, 7)]:
        obscure_cell(image, row, col)
    path = tmp_path / "partial.png"
    assert cv2.imwrite(str(path), image)
    sample = {
        "id": "partial",
        "cameras": {
            "fixed": {
                "image": path.name,
                "sha256": hashlib.sha256(path.read_bytes()).hexdigest(),
                "source": dict(source),
                "received_monotonic": 100.0,
                "received_at_unix": 1000.0,
                "connection_id": 1,
                "sequence": 1,
                "observation": calibration.observe(image),
            }
        },
    }
    clock = SimpleNamespace(monotonic=100.1, unix=1000.1)
    import mmc_coin_battery_station.calibration.marker_identity_runtime as runtime

    monkeypatch.setattr(runtime.time, "monotonic", lambda: clock.monotonic)
    monkeypatch.setattr(runtime.time, "time", lambda: clock.unix)
    camera = SimpleNamespace(
        topic=source["image_topic"], health_topic=source["health_topic"], mode="hardware"
    )
    return SimpleNamespace(
        gate=gate,
        sample=sample,
        directory=tmp_path,
        camera=camera,
        plan=plan,
        target=target,
        calibration=calibration,
        clock=clock,
        file=file,
    )


def test_live_partial_check_keeps_image_and_motion_scope_separate(runtime_scene):
    s = runtime_scene
    assert checked_marker_board(s.plan, s.calibration) == s.target
    result = s.gate.check(s.sample, s.directory, s.camera)
    assert result["status"] == "partial_code_match"
    assert result["frame_freshness_verified"]
    assert not result["image_assessment"]["frame_freshness_verified"]
    assert not result["image_assessment"]["inspection"]["strict_decode"]["found"]
    assert not result["native_target_corners_observed"]
    assert not result["motion_authorized"] and not result["physical_marker_centering_verified"]
    assert s.gate.check(s.sample, s.directory, s.camera)["status"] == "rejected"


@pytest.mark.parametrize(
    "bad",
    [
        "stale",
        "future",
        "nan",
        "wrong_source",
        "wrong_live_source",
        "changed_image",
        "path_escape",
        "missing_hash",
        "missing_receipt",
        "bad_sequence",
        "late_processing",
        "bad_code",
        "connection_change",
    ],
)
def test_runtime_evidence_rejects_stale_replayed_or_unbound_inputs(runtime_scene, monkeypatch, bad):
    s = runtime_scene
    row = s.sample["cameras"]["fixed"]
    if bad == "stale":
        row["received_at_unix"] -= 2
    elif bad == "future":
        row["received_monotonic"] += 1
    elif bad == "nan":
        row["received_monotonic"] = float("nan")
    elif bad == "wrong_source":
        row["source"]["image_topic"] = "/other"
    elif bad == "wrong_live_source":
        s.camera.health_topic = "/other"
    elif bad == "changed_image":
        (s.directory / row["image"]).write_bytes(b"changed")
    elif bad == "path_escape":
        row["image"] = "../other.png"
    elif bad == "missing_hash":
        row.pop("sha256")
    elif bad == "missing_receipt":
        row.pop("received_monotonic")
    elif bad == "bad_sequence":
        row["sequence"] = True
    elif bad == "late_processing":
        import mmc_coin_battery_station.calibration.marker_identity_runtime as runtime

        original = runtime.assess_marker_identity

        def delayed(*args, **kwargs):
            result = original(*args, **kwargs)
            s.clock.monotonic += 2
            return result

        monkeypatch.setattr(runtime, "assess_marker_identity", delayed)
    elif bad == "bad_code":
        path = s.directory / row["image"]
        image = cv2.imread(str(path), cv2.IMREAD_UNCHANGED)
        image[302:318, 302:318] = 255 - image[302:318, 302:318]
        assert cv2.imwrite(str(path), image)
        row["sha256"] = hashlib.sha256(path.read_bytes()).hexdigest()
    else:
        assert s.gate.check(s.sample, s.directory, s.camera)["status"] == "partial_code_match"
        row.update(connection_id=2, sequence=2, received_monotonic=100.05)
    result = s.gate.check(s.sample, s.directory, s.camera)
    assert result["status"] == "rejected" and result["rejection_reason"]
    assert not result["motion_authorized"]


@pytest.mark.parametrize("bad", ["target", "topic", "intrinsics", "file", "parameters", "mode"])
def test_partial_policy_plan_binding_is_checked_without_hardware(runtime_scene, bad):
    s = runtime_scene
    binding = s.plan["corner_alignment"]["marker_identity"]
    if bad == "target":
        data = copy.deepcopy(s.gate.inputs["reference"])
        data["evidence"]["marker_id"] = 5
        binding["reference"] = s.file("wrong-id.json", data)
    elif bad == "topic":
        s.plan["camera_topics"]["fixed"] = "/other"
    elif bad == "intrinsics":
        data = copy.deepcopy(s.gate.inputs["intrinsics"])
        data["camera_matrix"][0][0] += 1
        binding["intrinsics"] = s.file("changed-intrinsics.json", data)
    elif bad == "file":
        Path(binding["reference"]["path"]).write_text("{}")
    elif bad == "parameters":
        data = copy.deepcopy(s.gate.inputs["reference"])
        data["evidence"]["parameters"]["minimum_known_data_cells"] = 20
        binding["reference"] = s.file("changed-policy.json", data)
    else:
        s.plan["camera_mode"] = "sim"
    with pytest.raises(ValueError):
        checked_marker_board(s.plan, s.calibration)


@pytest.mark.parametrize("stage", ["approach", "correction", "descent"])
def test_runtime_rejection_precedes_each_marker_motion_stage(runtime_scene, monkeypatch, stage):
    s = runtime_scene
    s.sample["cameras"]["fixed"]["received_monotonic"] -= 2
    recorder = CornerAlignmentSampler.__new__(CornerAlignmentSampler)
    recorder.plan, recorder.directory = s.plan, s.directory
    recorder.marker_identity_runtime = s.gate
    recorder.cameras = {"fixed": s.camera}
    recorder.report = {"samples": []}
    recorder.save = lambda: None
    recorder.state = lambda: {"tcp_pose": {"position": [0, 0, 0.1], "orientation": [1, 0, 0, 0]}}
    recorder.snapshot = lambda *args: None
    recorder.free_reference = None
    s.plan["corner_alignment"]["iterations"] = 2

    def capture(self, *args):
        self.report["samples"].append(s.sample)

    monkeypatch.setattr(Sampler, "capture", capture)
    with pytest.raises(AcquisitionFault, match="stale"):
        if stage == "approach":
            recorder.move({}, "approach")
        elif stage == "correction":
            recorder.capture({"id": "correction"})
        else:
            recorder.monitored_move({}, "descent", None, descent=True)
    assert recorder.report["marker_identity_checks"][-1]["status"] == "rejected"


def test_partial_alignment_report_does_not_invent_direct_target_observation(
    runtime_scene, monkeypatch
):
    s = runtime_scene
    recorder = CornerAlignmentSampler.__new__(CornerAlignmentSampler)
    recorder.plan, recorder.directory = s.plan, s.directory
    recorder.marker_identity_runtime = s.gate
    recorder.cameras = {"fixed": s.camera}
    recorder.report = {"samples": [], "corner_alignment": []}
    recorder.save = lambda: None
    recorder.state = lambda: {
        "mode": "idle",
        "tcp_pose": {"position": [0, 0, 0.1], "orientation": [1, 0, 0, 0]},
    }
    recorder.snapshot = lambda *args: None
    recorder.free_reference = None
    recorder.alignment_geometry = lambda _: (
        {},
        {},
        {"axial_gap_m": 0.004, "tangential_error_m": 0.0},
    )
    s.plan["corner_alignment"].update(
        iterations=2,
        minimum_gap_m=0.0015,
        maximum_gap_m=0.007,
        tolerance_m=0.0002,
        error_limit_m=0.004,
    )

    def capture(self, *args):
        row = copy.deepcopy(s.sample)
        row["after"] = recorder.state()
        row["cameras"]["fixed"].update(
            sequence=len(self.report["samples"]) + 1,
            received_monotonic=100.0 + len(self.report["samples"]) * 0.01,
        )
        self.report["samples"].append(row)

    reached_contact = []
    monkeypatch.setattr(Sampler, "capture", capture)
    monkeypatch.setattr(ContactSampler, "capture", lambda *args: reached_contact.append(True))
    recorder.capture({"id": "alignment"})
    assert reached_contact == [True]  # Synthetic gate test, no robot exists.
    assert len(recorder.report["corner_alignment"]) == 2
    assert all(not row["target_directly_observed"] for row in recorder.report["corner_alignment"])
    assert all(
        row["marker_identity_status"] == "partial_code_match"
        for row in recorder.report["corner_alignment"]
    )


def test_empty_board_is_a_recorded_rejection(scene):
    scene[1][:] = 255
    result = assess(scene)
    assert result["status"] == "rejected" and result["rejection_reasons"]
    assert not result["identity_evidence_accepted"]
