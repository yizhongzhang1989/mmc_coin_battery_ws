import copy
import json
import socket
from pathlib import Path

import pytest
from station_runtime.deployment import load_deployment, load_environment
from station_runtime.observations import mock_state
from station_runtime.processes import ComponentLock, require_available_port
from station_runtime.readiness import Readiness
from station_runtime.robot_process import command

SITE_CONFIG = Path(__file__).parents[2] / "ros2/mmc_coin_battery_station/config/workstation.json"


def config():
    return load_deployment(SITE_CONFIG)


def test_stages_require_every_fresh_component_and_never_require_enable():
    now = [1000.0]
    data = config()
    tracker = Readiness(data, "sim", clock=lambda: now[0], wall_clock=lambda: now[0])
    assert not tracker.ready("dashboard")
    tracker.receive("dashboard", {"ready": True, "mode": "sim", "received_unix": now[0]})
    assert tracker.ready("dashboard") and not tracker.ready("sensors")
    for sensor in data["sensors"]:
        tracker.receive(sensor["id"], {"ready": True, "mode": "sim", "received_unix": now[0]})
    assert tracker.ready("sensors") and not tracker.ready("robots")
    for robot in data["robots"]:
        tracker.receive(robot["id"], dict(mock_state(), enabled=False), robot=True)
    assert tracker.ready("robots")
    now[0] += data["freshness_s"]
    assert not tracker.ready("dashboard") and not tracker.ready("robots")


@pytest.mark.parametrize(
    "message",
    [
        None,
        {},
        {"received_unix": "now"},
        {"received_unix": float("nan"), "ready": True, "mode": "sim"},
        {"received_unix": 999, "ready": True, "mode": "hardware"},
        {"received_unix": 1005, "ready": True, "mode": "sim"},
        {"received_unix": 1000, "ready": "true", "mode": "sim"},
    ],
)
def test_bad_old_or_wrong_mode_health_cannot_authorize_startup(message):
    tracker = Readiness(config(), "sim", clock=lambda: 1000, wall_clock=lambda: 1000)
    tracker.receive("dashboard", message)
    assert not tracker.ready("dashboard")


def test_controller_fault_and_source_age_are_retained():
    tracker = Readiness(config(), "hardware", clock=lambda: 1000)
    tracker.receive("arm_piper", dict(mock_state(), errors=["fault"]), robot=True)
    assert not tracker.report()["arm_piper"]["ready"]
    tracker.receive("arm_piper", dict(mock_state(), feedback_age=10.0), robot=True)
    assert tracker.report()["arm_piper"]["reason"] == "stale_feedback"


def test_environment_values_are_data_and_existing_environment_wins(tmp_path, monkeypatch):
    monkeypatch.setenv("STATION_TEST_EXISTING", "kept")
    monkeypatch.delenv("STATION_TEST_LITERAL", raising=False)
    env = tmp_path / "camera.env"
    env.write_text(
        "STATION_TEST_EXISTING=replace\nSTATION_TEST_LITERAL='$(touch should-not-exist)'\n"
    )
    load_environment([env.name], tmp_path)
    import os

    assert os.environ["STATION_TEST_EXISTING"] == "kept"
    assert os.environ["STATION_TEST_LITERAL"] == "$(touch should-not-exist)"
    assert not (tmp_path / "should-not-exist").exists()


def test_component_lock_and_port_conflict_do_not_take_over_existing_owner(tmp_path):
    first = ComponentLock(str(tmp_path))
    try:
        with pytest.raises(RuntimeError, match="already owned"):
            ComponentLock(str(tmp_path))
    finally:
        first.close()
    second = ComponentLock(str(tmp_path))
    second.close()
    with socket.socket() as listener:
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        with pytest.raises(RuntimeError, match="occupied"):
            require_available_port("127.0.0.1", listener.getsockname()[1])


@pytest.mark.parametrize("model", ["nero", "piper"])
def test_dependency_command_uses_manifest_and_explicit_ros_backend(tmp_path, monkeypatch, model):
    monkeypatch.setenv("PIPER_WORKSPACE", str(tmp_path.parent / "old_external_workspace"))
    root = tmp_path / "dep"
    (root / ".venv/bin").mkdir(parents=True)
    (root / ".venv/bin/python").touch()
    manifest = tmp_path / "config/dependencies.json"
    manifest.parent.mkdir()
    manifest.write_text(
        json.dumps(
            {
                "dependencies": [
                    {
                        "name": model + "_control",
                        "env": "STATION_TEST_UNSET_ROOT",
                        "local_path": "dep",
                        "submodule_path": "dep",
                    }
                ]
            }
        )
    )
    data = config()
    for entry in data["robots"]:
        entry.pop("setup_script")
    _, robot, argv = command(data, "arm_" + model, "sim", manifest)
    assert argv[:3] == [str(root / ".venv/bin/python"), "-m", model + "_control"]
    assert argv[argv.index("--backend") + 1] == "sim" and "--ros" in argv
    assert str(robot["ports"]["sim"]) in argv
    if model == "piper":
        import os

        assert os.environ["PIPER_WORKSPACE"] == str(root / "vendor/Piper_workspace")


@pytest.mark.parametrize("mutation", ["duplicate_id", "port_conflict", "auto_enable"])
def test_invalid_deployment_rejected_before_startup(tmp_path, mutation):
    data = copy.deepcopy(config())
    if mutation == "duplicate_id":
        data["sensors"][0]["id"] = "dashboard"
    elif mutation == "port_conflict":
        data["robots"][0]["ports"]["sim"] = data["dashboard"]["port"]
    else:
        data["robots"][0]["arguments"]["hardware"].append("--launch-driver")
    path = tmp_path / "deployment.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        load_deployment(path)
