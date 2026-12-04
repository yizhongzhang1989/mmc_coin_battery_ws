"""Persistent console evidence and replay plans cannot invent successful captures."""

import hashlib
import json
import time
from pathlib import Path

import cv2
import numpy as np
import pytest
from mmc_coin_battery_station.calibration.console_sessions import CalibrationSessions, safe_child

ROOT = Path(__file__).parents[2]
TOOLKIT = ROOT / "third_party/industry_cv/third_party/camera_calibration_toolkit"
PATTERN = json.loads(
    (TOOLKIT / "sample_data/apriltag_test_images/chessboard_config.json").read_text()
)


def state():
    return dict(
        backend="simulation",
        connected=True,
        errors=[],
        mode="idle",
        feedback_age=0.01,
        velocities=[0.0] * 6,
        positions=[0.0] * 6,
        joint_names=["j" + str(i) for i in range(6)],
        tcp_pose=dict(position=[0.2, 0, 0.4], orientation=[0, 0, 0, 1]),
        frames={"revision": 1},
        control_lease={"active": False, "owner": None},
    )


def session(tmp_path):
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    value = store.create(
        robot_id="arm",
        camera_id="camera",
        pattern=PATTERN,
        calibration_mode="eye_in_hand",
        frames=state()["frames"],
        board_frame="board_A",
        setup_id="installation_1",
    )
    return store, value


def append(store, value, **changes):
    observation = dict(found=True, count=16, pattern_sha256=value["pattern_sha256"])
    args = dict(
        image=np.zeros((80, 100, 3), np.uint8),
        before=state(),
        after=state(),
        observation=observation,
        timestamp=time.time(),
        split="fit",
    )
    args.update(changes)
    return store.append(value["id"], **args)


def test_image_and_measured_coordinates_persist_without_duplicates(tmp_path):
    store, value = session(tmp_path)
    sample = append(store, value)
    restored = CalibrationSessions(tmp_path, TOOLKIT, "sim").read(value["id"])
    assert restored["sample_count"] == 1
    assert restored["samples"][0]["end_to_base"][2][3] == 0.4
    path = store.directory(value["id"]) / sample["image"]
    assert cv2.imread(str(path)).shape == (80, 100, 3)
    assert hashlib.sha256(path.read_bytes()).hexdigest() == sample["image_sha256"]
    with pytest.raises(ValueError, match="duplicate"):
        append(store, value, split="validation")
    assert store.read(value["id"])["sample_count"] == 1
    assert CalibrationSessions(tmp_path, TOOLKIT, "hardware").list() == []


@pytest.mark.parametrize("change", ["moved", "frames", "mode", "old_image", "moving", "board"])
def test_capture_rejections_do_not_create_successful_records(tmp_path, change):
    store, value = session(tmp_path)
    after = state()
    args = {}
    if change == "moved":
        after["tcp_pose"]["position"][0] += 0.001
    if change == "frames":
        after["frames"]["revision"] = 2
    if change == "mode":
        after["backend"] = "hardware"
    if change == "old_image":
        args["timestamp"] = time.time() - 10
    if change == "moving":
        after["velocities"][0] = 0.1
    if change == "board":
        args["observation"] = {"found": False, "count": 0}
    with pytest.raises(ValueError):
        append(store, value, after=after, **args)
    assert store.read(value["id"])["samples"] == []


def test_replay_preserves_order_split_and_requires_unchanged_frames_bounds(tmp_path):
    store, value = session(tmp_path)
    first = append(store, value)
    second_state = state()
    second_state["tcp_pose"]["position"][0] += 0.005
    second = append(
        store,
        value,
        image=np.ones((80, 100, 3), np.uint8),
        split="validation",
        before=second_state,
        after=second_state,
    )
    plan = store.replay_plan(
        value["id"],
        state(),
        workspace_min=[0, -0.2, 0],
        workspace_max=[0.5, 0.2, 0.6],
        sample_ids=[second["id"], first["id"]],
    )
    assert [p["split"] for p in plan["waypoints"]] == ["validation", "fit"]
    assert plan["waypoints"][0]["pose"] == second_state["tcp_pose"]
    altered = state()
    altered["frames"]["revision"] = 2
    with pytest.raises(ValueError, match="frames"):
        store.replay_plan(
            value["id"], altered, workspace_min=[0, -0.2, 0], workspace_max=[0.5, 0.2, 0.6]
        )
    with pytest.raises(ValueError, match="outside"):
        store.replay_plan(
            value["id"], state(), workspace_min=[0, -0.2, 0], workspace_max=[0.1, 0.2, 0.6]
        )
    with pytest.raises(ValueError, match="unknown"):
        store.replay_plan(
            value["id"],
            state(),
            workspace_min=[0, -0.2, 0],
            workspace_max=[0.5, 0.2, 0.6],
            sample_ids=["missing"],
        )


def test_solve_retains_minimum_independent_evidence_and_paths(tmp_path):
    store, value = session(tmp_path)
    append(store, value)
    with pytest.raises(ValueError, match="30 fitting"):
        store.solve(value["id"])
    with pytest.raises(ValueError, match="inside"):
        safe_child(store.directory(value["id"]), "../../outside.txt")
    with pytest.raises(ValueError, match="identity"):
        store.read("../escape")


def rendered_session(tmp_path, mode="eye_in_hand"):
    """Rendered independent views exercise the real toolkit; no hardware claim."""
    from industry_cv import CameraCalibration
    from scipy.spatial.transform import Rotation

    pattern = {
        "pattern_id": "standard_chessboard",
        "parameters": {"width": 8, "height": 6, "square_size": 0.02},
    }
    workflow = CameraCalibration(TOOLKIT, pattern)
    store = CalibrationSessions(tmp_path, TOOLKIT, "sim")
    value = store.create(
        robot_id="arm",
        camera_id="camera",
        pattern=pattern,
        calibration_mode=mode,
        frames=state()["frames"],
    )
    texture = workflow.pattern.generate_pattern_image(pixel_per_square=100)
    h, w = texture.shape[:2]
    pixels = np.float32([[0, 0], [w - 1, 0], [w - 1, h - 1], [0, h - 1]])
    corners = np.float32([[-0.02, -0.02, 0], [0.16, -0.02, 0], [0.16, 0.12, 0], [-0.02, 0.12, 0]])
    matrix = np.array([[900.0, 0, 480], [0, 910.0, 360], [0, 0, 1]])
    camera_to_tcp = np.eye(4)
    camera_to_tcp[:3, :3] = Rotation.from_rotvec([0.08, -0.06, 0.12]).as_matrix()
    camera_to_tcp[:3, 3] = [0.03, -0.02, 0.06]
    board_to_base = np.eye(4)
    board_to_base[:3, 3] = [0.4, 0, 0.2]
    rng = np.random.default_rng(42)
    for i in range(36):
        rotation = rng.uniform(-0.35, 0.35, 3)
        translation = [
            -0.07 + rng.uniform(-0.03, 0.03),
            -0.05 + rng.uniform(-0.03, 0.03),
            0.5 + rng.uniform(-0.06, 0.08),
        ]
        projection = cv2.projectPoints(corners, rotation, np.array(translation), matrix, None)[
            0
        ].reshape(-1, 2)
        warp = cv2.getPerspectiveTransform(pixels, projection.astype(np.float32))
        image = cv2.warpPerspective(texture, warp, (960, 720), borderValue=(230, 230, 230))
        observation = workflow.observe(image)
        assert observation["count"] == 48
        board_to_camera = np.eye(4)
        board_to_camera[:3, :3] = Rotation.from_rotvec(rotation).as_matrix()
        board_to_camera[:3, 3] = translation
        if mode == "eye_to_hand":
            # For this fixture the named constants represent base→camera and board→TCP.
            tcp = np.linalg.inv(board_to_base) @ board_to_camera @ np.linalg.inv(camera_to_tcp)
        else:
            tcp = board_to_base @ np.linalg.inv(board_to_camera) @ np.linalg.inv(camera_to_tcp)
        feedback = state()
        feedback["tcp_pose"] = {
            "position": tcp[:3, 3].tolist(),
            "orientation": Rotation.from_matrix(tcp[:3, :3]).as_quat().tolist(),
        }
        store.append(
            value["id"],
            image=image,
            before=feedback,
            after=feedback,
            observation=observation,
            timestamp=time.time(),
            split="fit" if i < 30 else "validation",
        )
    result = store.solve(value["id"])
    assert result["status"] == "computed"
    assert result["accepted"] is False
    assert len(result["fit_ids"]) == 30 and len(result["validation_ids"]) == 6
    assert result["intrinsics"]["rms_error"] < 0.5
    if mode != "intrinsic":
        assert all(v["chain_reprojection_rms_px"] < 3 for v in result["validation"])
        key, expected = (
            ("base2cam_matrix", board_to_base)
            if mode == "eye_to_hand"
            else ("cam2end_matrix", camera_to_tcp)
        )
        np.testing.assert_allclose(result["handeye"][key], expected, atol=0.02)
    for page in result["reports"].values():
        assert (store.directory(value["id"]) / result["id"] / page["html"]).is_file()
    assert store.solution(value["id"])["id"] == result["id"]


def test_native_toolkit_solves_distinct_virtual_views_and_emits_reports(tmp_path):
    rendered_session(tmp_path)


@pytest.mark.parametrize("mode", ["eye_to_hand", "intrinsic"])
def test_other_calibration_modes_keep_their_transform_and_report_contracts(tmp_path, mode):
    rendered_session(tmp_path, mode)
