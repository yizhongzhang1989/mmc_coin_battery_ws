import copy

import pytest
from station_runtime.devices import DeviceDirectory, topic_endpoint, validate_descriptor


def descriptor(**changes):
    return dict(
        schema_version=1,
        station_id="test",
        id="temperature",
        instance_id="first",
        kind="sensor",
        mode="sim",
        sequence=1,
        issued_unix=1000.0,
        ttl_s=2.0,
        topics={"temperature": topic_endpoint("/lab/temperature", "sensor_msgs/msg/Temperature")},
        **changes,
    )


def test_directory_replay_expiry_restart_conflict_and_mode_isolation():
    now = [1000.0]
    directory = DeviceDirectory("test", "sim", clock=lambda: now[0], wall_clock=lambda: now[0])
    first = descriptor()
    assert directory.receive(first)
    assert not directory.receive(first)  # repeating retained messages cannot refresh liveness
    assert not directory.receive(dict(first, mode="hardware"))
    assert not directory.receive(dict(first, station_id="other"))
    assert directory.snapshot()["temperature"]["status"] == "online"
    now[0] += 1
    second = dict(first, instance_id="second", issued_unix=now[0])
    assert directory.receive(second)
    assert directory.snapshot()["temperature"]["status"] == "conflict"
    now[0] += 1.1
    assert directory.snapshot()["temperature"]["descriptor"]["instance_id"] == "second"
    now[0] += 1
    assert directory.snapshot()["temperature"]["status"] == "offline"
    assert not directory.receive(dict(first, sequence=99))
    assert not directory.receive(dict(first, sequence=99, issued_unix=now[0] + 1))


def test_descriptor_mutation_requires_new_instance_and_does_not_refresh_old_one():
    now = [1000.0]
    directory = DeviceDirectory("test", "sim", clock=lambda: now[0], wall_clock=lambda: now[0])
    first = descriptor()
    directory.receive(first)
    mutated = copy.deepcopy(first)
    mutated.update(sequence=2, issued_unix=1001)
    mutated["topics"]["temperature"]["name"] = "/changed"
    now[0] = 1001
    with pytest.raises(ValueError, match="immutable"):
        directory.receive(mutated)
    now[0] = 1002
    assert directory.snapshot()["temperature"]["status"] == "offline"


@pytest.mark.parametrize(
    "field,value",
    [
        ("schema_version", True),
        ("mode", "unknown"),
        ("ttl_s", float("nan")),
        ("sequence", True),
        ("id", "bad/name"),
        ("topics", {}),
    ],
)
def test_invalid_declarations_rejected(field, value):
    data = descriptor()
    data[field] = value
    with pytest.raises(ValueError):
        validate_descriptor(data)


def test_robot_declaration_must_have_state_and_cannot_advertise_arbitrary_commands():
    data = descriptor()
    data["kind"] = "robot"
    with pytest.raises(ValueError, match="state"):
        validate_descriptor(data)
    data["topics"] = {"state": topic_endpoint("/new_robot/state", "std_msgs/msg/String")}
    data["services"] = {"enable": {"name": "/new_robot/enable", "type": "std_srvs/srv/Trigger"}}
    with pytest.raises(ValueError, match="services"):
        validate_descriptor(data)
