import copy

import pytest
from mmc_coin_battery_station.calibration.marker_target import select_target


def observations():
    markers = [
        {"id": 2, "board_center_m": [0.02, 0, 0], "center_px": [30, 40]},
        {"id": 1, "board_center_m": [-0.02, 0, 0], "center_px": [10, 20]},
    ]
    return {c: {"pattern_sha256": "same", "markers": copy.deepcopy(markers)} for c in ["a", "b"]}


def test_common_target_selection_is_deterministic_and_not_motion_permission():
    views = observations()
    target = select_target(views, [0, 0, 0], ["a", "b"], "a")
    assert target["marker_id"] == 1
    assert target["frame"] == "board"
    assert not target["motion_authorized"] and not target["physical_contact_verified"]
    views["b"]["markers"] = views["b"]["markers"][:1]
    assert select_target(views, [0, 0, 0], ["a", "b"], "a")["marker_id"] == 2
    views["b"]["markers"] = []
    assert select_target(views, [0, 0, 0], ["a", "b"], "a") is None


def test_different_boards_and_invalid_camera_selection_are_rejected():
    views = observations()
    views["b"]["pattern_sha256"] = "another board"
    with pytest.raises(ValueError, match="same board"):
        select_target(views, [0, 0, 0], ["a", "b"], "a")
    with pytest.raises(ValueError, match="target camera"):
        select_target(views, [0, 0, 0], ["b"], "a")
