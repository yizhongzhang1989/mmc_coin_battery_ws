"""Known transforms connect arbitrary devices; different installations never do."""

import copy
import time
from types import SimpleNamespace

import numpy as np
import pytest
from mmc_coin_battery_station.calibration.console import CalibrationConsole


def transform(x):
    value = np.eye(4)
    value[0, 3] = x
    return value.tolist()


@pytest.mark.parametrize("mode", ["eye_in_hand", "eye_to_hand"])
def test_shared_board_links_multiple_robot_bases_with_explicit_directions(mode):
    console = CalibrationConsole.__new__(CalibrationConsole)
    summaries = [
        dict(
            id=str(i),
            robot_id=f"arm_{i}",
            camera_id=f"camera_{i}",
            board_frame="shared",
            setup_id="installation",
            frames={"revision": 1},
            calibration_mode=mode,
            solutions=["result"],
        )
        for i in range(2)
    ]
    # An unrelated installation must never place a third robot into this scene.
    summaries.append(dict(summaries[0], id="other", robot_id="unrelated", setup_id="other"))
    results = {
        str(i): {
            "handeye": {
                "cam2end_matrix": transform(0.1),
                "target2base_matrix": transform(0.5 + i),
                "base2cam_matrix": transform(0.2 + i),
                "target2end_matrix": transform(0.1),
            }
        }
        for i in range(2)
    }
    console.store = SimpleNamespace(
        list=lambda: list(reversed(summaries)),
        solution=results.__getitem__,
        read=lambda _: {"samples": []},
    )
    console.feedback = {
        f"arm_{i}": (
            time.monotonic(),
            {
                "frames": {"revision": 1},
                "tcp_pose": {"position": [i * 0.3, 0, 0], "orientation": [0, 0, 0, 1]},
            },
        )
        for i in range(2)
    }
    console.board = None
    scene = console.scene(summaries[0])
    poses = {scene["root"]: np.eye(4)}
    for _ in range(6):
        for edge in scene["edges"]:
            a, b, matrix = edge["parent"], edge["child"], np.array(edge["matrix"])
            if a in poses:
                poses[b] = poses[a] @ matrix
            elif b in poses:
                poses[a] = poses[b] @ np.linalg.inv(matrix)
    assert len(scene["cameras"]) == 2 and len(scene["boards"]) == 1
    assert not any("unrelated" in name for name in poses)
    np.testing.assert_allclose(
        poses["robot/arm_1/base"], transform(-1 if mode == "eye_in_hand" else -0.3)
    )
    expected_camera = 0.1 if mode == "eye_in_hand" else -0.2
    np.testing.assert_allclose(poses["camera/camera_0"], transform(expected_camera))
    # A changed controller frame version invalidates the corresponding extrinsics.
    changed = copy.deepcopy(console.feedback["arm_1"][1])
    changed["frames"]["revision"] = 2
    console.feedback["arm_1"] = (time.monotonic(), changed)
    assert [c["id"] for c in console.scene(summaries[0])["cameras"]] == ["camera_0"]
