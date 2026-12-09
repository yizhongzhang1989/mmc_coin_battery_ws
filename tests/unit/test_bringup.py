import copy
import json
import socket
from pathlib import Path

import pytest
from station_runtime.deployment import load_deployment, load_environment
from station_runtime.observations import mock_state
from station_runtime.processes import ComponentLock, require_available_port
from station_runtime.readiness import Readiness
from station_runtime.robot_dashboard import command as dashboard_command
from station_runtime.robot_process import command

SITE_CONFIG = Path(__file__).parents[2] / "config/workstation.json"


def config():
    return load_deployment(SITE_CONFIG)


def test_stages_require_every_fresh_component_and_never_require_enable():
    now = [1000.0]
    data = config()
    tracker = Readiness(data, "sim", clock=lambda: now[0], wall_clock=lambda: now[0])
    assert not tracker.ready("dashboard")
    tracker.receive("dashboard", {"ready": True, "mode": "sim", "received_unix": now[0]})
    assert not tracker.ready("dashboard")
    tracker.receive("status_store", {"ready": True, "mode": "sim", "received_unix": now[0]})
    assert tracker.ready("infrastructure")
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


@pytest.mark.parametrize("domain", [True, -1, 233, "42"])
def test_station_domain_requires_valid_integer(tmp_path, domain):
    data = config()
    data["ros_domain_id"] = domain
    path = tmp_path / "station.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="ros_domain_id"):
        load_deployment(path)


def test_robot_cannot_override_station_domain(tmp_path):
    data = config()
    data["robots"][0]["environment"] = {"ROS_DOMAIN_ID": "7"}
    path = tmp_path / "station.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError, match="station-owned"):
        load_deployment(path)


def test_missing_dashboard_does_not_gate_sensors_or_controllers():
    data = config()
    now = 1000.0
    tracker = Readiness(data, "sim", clock=lambda: now, wall_clock=lambda: now)
    tracker.receive("status_store", {"ready": True, "mode": "sim", "received_unix": now})
    for sensor in data["sensors"]:
        tracker.receive(sensor["id"], {"ready": True, "mode": "sim", "received_unix": now})
    for robot in data["robots"]:
        tracker.receive(robot["id"], mock_state(), robot=True)
    assert not tracker.ready("dashboard")
    assert tracker.ready("sensors") and tracker.ready("robots")
    assert tracker.report()["dashboard"]["ready"] is False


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


def test_camera_launch_injects_selected_environment_loaded_after_launch_context(
    tmp_path, monkeypatch
):
    from station_runtime.node_parameters import camera_environment

    # LaunchContext has already copied its environment when build() reads env files.
    # Explicit additional_env must therefore carry the selected camera's variables.
    for key in ("TEST_CAMERA_HOST", "TEST_CAMERA_PASSWORD", "TEST_USB_DEVICE"):
        monkeypatch.delenv(key, raising=False)
    env = tmp_path / "camera.env"
    env.write_text(
        "TEST_CAMERA_HOST=localhost\nTEST_CAMERA_PASSWORD=example\nTEST_USB_DEVICE=/dev/example\n"
    )
    load_environment([env.name], tmp_path)
    assert camera_environment({"env_prefix": "TEST_CAMERA"}) == {
        "TEST_CAMERA_HOST": "localhost",
        "TEST_CAMERA_PASSWORD": "example",
    }
    assert camera_environment({"device_env": "TEST_USB_DEVICE"}) == {
        "TEST_USB_DEVICE": "/dev/example"
    }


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
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("127.0.0.1", 0))
        listener.listen()
        with pytest.raises(RuntimeError, match="occupied"):
            require_available_port("127.0.0.1", listener.getsockname()[1])


def test_port_preflight_allows_restart_after_server_closes_connection():
    with socket.socket() as listener, socket.socket() as client:
        listener.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        listener.bind(("127.0.0.1", 0))
        address = listener.getsockname()
        listener.listen()
        client.settimeout(2)
        client.connect(address)
        connection, _ = listener.accept()
        # Server sends FIN first, leaving its local port in TIME_WAIT.
        connection.close()
        assert client.recv(1) == b""
    require_available_port(*address)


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
    if model == "piper":
        assert "--port" not in argv and "ports" not in robot
    else:
        assert str(robot["ports"]["sim"]) in argv
    if model == "piper":
        import os

        assert os.environ["PIPER_WORKSPACE"] == str(tmp_path.parent / "old_external_workspace")
        assert argv[argv.index("--config") + 1] == str(root / "config/piper.yaml")


@pytest.mark.parametrize(
    "mutation", ["duplicate_id", "status_service_id", "port_conflict", "auto_enable"]
)
def test_invalid_deployment_rejected_before_startup(tmp_path, mutation):
    data = copy.deepcopy(config())
    if mutation == "duplicate_id":
        data["sensors"][0]["id"] = "dashboard"
    elif mutation == "status_service_id":
        data["sensors"][0]["id"] = "status_store"
    elif mutation == "port_conflict":
        data["robots"][0]["ports"]["sim"] = data["dashboard"]["port"]
    else:
        data["robots"][0]["arguments"]["hardware"].append("--launch-driver")
    path = tmp_path / "deployment.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        load_deployment(path)


@pytest.mark.parametrize("mode", ["sim", "hardware"])
def test_robot_dashboard_targets_selected_controller_without_starting_it(tmp_path, mode):
    root = tmp_path / "piper"
    (root / ".venv/bin").mkdir(parents=True)
    (root / ".venv/bin/python").touch()
    manifest = tmp_path / "config/dependencies.json"
    manifest.parent.mkdir()
    manifest.write_text(
        json.dumps({"dependencies": [{"name": "piper_control", "submodule_path": "piper"}]})
    )
    data = config()
    _, argv = dashboard_command(data, "arm_piper", mode, manifest, "8900")
    assert argv[:3] == [str(root / ".venv/bin/python"), "-m", "piper_control.dashboard"]
    robot = next(r for r in data["robots"] if r["id"] == "arm_piper")
    assert argv[argv.index("--namespace") + 1] == robot["namespace"]
    assert "--controller-url" not in argv
    assert argv[argv.index("--port") + 1] == "8900"
    robot.pop("dashboard")
    with pytest.raises(ValueError, match="no dashboard configured"):
        dashboard_command(data, "arm_piper", mode, manifest, "8900")


@pytest.mark.parametrize("problem", ["bad_host", "bad_module"])
def test_robot_dashboard_configuration_is_validated(tmp_path, problem):
    data = config()
    client = data["robots"][0]["dashboard"]
    if problem == "bad_host":
        client["host"] = "0.0.0.0"
    else:
        client["module"] = "invalid module"
    path = tmp_path / "station.json"
    path.write_text(json.dumps(data))
    with pytest.raises(ValueError):
        load_deployment(path)


@pytest.mark.parametrize("port", ["", "true", True, "0", "-1", "65536", "8090.5", "8093", "8098"])
def test_robot_dashboard_rejects_invalid_or_conflicting_port_before_loading_dependency(port):
    with pytest.raises(ValueError, match="dashboard_port"):
        dashboard_command(config(), "arm_piper", "hardware", None, port)


def test_native_ros_robot_descriptor_does_not_require_http_port():
    from station_runtime.devices import robot_descriptor

    data = config()
    robot = next(r for r in data["robots"] if r["id"] == "arm_piper")
    descriptor = robot_descriptor(data, robot, "sim")
    assert descriptor["services"]["control"]["name"] == "/piper/control"
    assert "dashboard_url" not in descriptor["presentation"]
