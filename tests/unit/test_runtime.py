import copy

import pytest
from mmc_coin_battery_station.application import create_runtime
from mmc_coin_battery_station.cli import main
from station_runtime.config import StationConfig
from station_runtime.observations import ObservationStore, mock_state


def config_dict():
    return {
        "schema_version": 1,
        "station_id": "test_station",
        "mode": "ros_observe",
        "feedback_timeout_s": 0.5,
        "robots": [
            {"robot_id": "left", "namespace": "/test/left"},
            {"robot_id": "right", "namespace": "/test/right"},
        ],
    }


@pytest.mark.parametrize(
    "field,value",
    [
        ("schema_version", 2),
        ("schema_version", True),
        ("station_id", "bad/name"),
        ("mode", "hardware"),
        ("mode", "production"),
        ("feedback_timeout_s", 0),
        ("feedback_timeout_s", float("nan")),
        ("feedback_timeout_s", float("inf")),
        ("feedback_timeout_s", True),
        ("robots", []),
        ("typo", 1),
    ],
)
def test_configuration_rejects_unsupported_values(field, value):
    data = config_dict()
    data[field] = value
    with pytest.raises(ValueError):
        StationConfig.from_dict(data)


@pytest.mark.parametrize(
    "field,value",
    [
        ("robot_id", "left"),
        ("namespace", "/test/left"),
        ("namespace", "relative"),
        ("namespace", "/"),
        ("namespace", "/trailing/"),
        ("namespace", "/test_station"),
    ],
)
def test_configuration_rejects_ambiguous_robot_routes(field, value):
    data = config_dict()
    data["robots"][1][field] = value
    with pytest.raises(ValueError):
        StationConfig.from_dict(data)


def test_feedback_must_cover_every_robot_and_expire():
    now = [10.0]
    runtime = create_runtime(StationConfig.from_dict(config_dict()))
    runtime.observations = ObservationStore(("left", "right"), clock=lambda: now[0])
    assert runtime.execute("self_check")["state"] == "failed"
    runtime.observations.receive("left", mock_state())
    assert not runtime.status()["diagnostics_ok"]
    runtime.observations.receive("right", mock_state())
    assert runtime.execute("self_check")["state"] == "succeeded"
    now[0] += 0.5
    result = runtime.execute("self_check")
    assert result["state"] == "failed"
    assert result["details"]["left"]["reason"] == "STALE_FEEDBACK"
    runtime.observations.receive("left", mock_state())
    assert not runtime.status()["diagnostics_ok"]  # One arm cannot refresh the other.


@pytest.mark.parametrize(
    "update,reason",
    [
        ({"positions": [float("nan")]}, "INVALID_FEEDBACK"),
        ({"velocities": []}, "INVALID_FEEDBACK"),
        ({"efforts": [True]}, "INVALID_FEEDBACK"),
        ({"joint_names": ["x", "x"]}, "INVALID_FEEDBACK"),
        ({"joint_names": [[]]}, "INVALID_FEEDBACK"),
        ({"connected": "true"}, "INVALID_FEEDBACK"),
        ({"connected": False}, "DISCONNECTED"),
        ({"errors": ["fault"]}, "CONTROLLER_ERROR"),
        ({"feedback_age": 0.5}, "STALE_FEEDBACK"),
        ({"feedback_age": -1}, "INVALID_FEEDBACK"),
        ({"feedback_age": None}, "INVALID_FEEDBACK"),
    ],
)
def test_bad_feedback_replaces_previously_good_sample(update, reason):
    observations = ObservationStore(("robot",))
    observations.receive("robot", mock_state())
    state = mock_state()
    state.update(update)
    observations.receive("robot", state)
    assert observations.report(0.5)["robot"]["reason"] == reason


def test_controller_age_and_receive_age_are_combined():
    now = [0.0]
    observations = ObservationStore(("robot",), clock=lambda: now[0])
    state = mock_state()
    state["feedback_age"] = 0.3
    observations.receive("robot", state)
    now[0] = 0.21
    assert observations.report(0.5)["robot"]["reason"] == "STALE_FEEDBACK"


def test_malformed_payload_and_unknown_robot():
    observations = ObservationStore(("robot",))
    observations.receive("robot", None)
    assert observations.report(0.5)["robot"]["reason"] == "INVALID_FEEDBACK"
    with pytest.raises(KeyError):
        observations.receive("other", mock_state())


def test_request_identity_and_planned_task_are_explicit():
    runtime = create_runtime(StationConfig.from_dict(config_dict()))
    first = runtime.execute("self_check", "request-1")
    original = copy.deepcopy(first)
    first["details"].clear()
    assert runtime.execute("self_check", "request-1") == original
    assert runtime.execute("board_to_board", "request-1")["code"] == "REQUEST_ID_CONFLICT"
    assert runtime.execute("board_to_board")["code"] == "NOT_IMPLEMENTED"
    assert runtime.execute("battery_install")["code"] == "NOT_IMPLEMENTED"
    assert runtime.execute("invented_task")["code"] == "UNKNOWN_TASK"
    assert runtime.status()["motion_enabled"] is False
    with pytest.raises(ValueError):
        runtime.execute("self_check", "")


def test_cli_mock_and_plan(capsys):
    assert main(["self-check"]) == 0
    assert '"mode": "mock"' in capsys.readouterr().out
    assert main(["run", "board_to_board"]) == 2
    assert "NOT_IMPLEMENTED" in capsys.readouterr().out
    assert main(["plan", "board_to_board"]) == 0
    assert '"executable": false' in capsys.readouterr().out


def test_cli_cannot_claim_ros_diagnostics_without_spinning(tmp_path, capsys):
    import json

    path = tmp_path / "config.json"
    path.write_text(json.dumps(config_dict()))
    assert main(["--config", str(path), "self-check"]) == 2
    assert "INVALID_INPUT" in capsys.readouterr().out
