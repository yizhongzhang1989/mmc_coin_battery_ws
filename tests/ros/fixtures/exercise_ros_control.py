"""Run only an explicitly selected simulation backend; never import a hardware backend."""

import argparse
import importlib
import json
import time
import urllib.request
import uuid

from robot_application_toolkit.ros_state import RosRobotClient


def expect_error(callback, text):
    try:
        callback()
    except (RuntimeError, TimeoutError) as exc:
        assert text in str(exc), str(exc)
    else:
        raise AssertionError("expected rejection: " + text)


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("model", choices=["nero", "piper"])
    args = parser.parse_args()
    module = args.model + "_control"
    model = importlib.import_module(module + ".model").RobotModel()
    backend = importlib.import_module(module + ".backends.simulation").SimulationBackend(model)
    controller = (
        importlib.import_module(module + ".controller").RobotController(backend, model).start()
    )
    bridge_type = importlib.import_module(module + ".ros_bridge").RosBridge
    namespace = "/control_test_" + uuid.uuid4().hex
    bridge = bridge_type(controller, namespace=namespace)
    owner = RosRobotClient.from_device(
        {
            "kind": "robot",
            "mode": "sim",
            "topics": {"state": {"name": namespace + "/state", "type": "std_msgs/msg/String"}},
            "services": {
                "control": {
                    "name": namespace + "/control",
                    "type": "robot_application_interfaces/srv/Control",
                }
            },
        },
        mode="sim",
    )
    outsider = RosRobotClient(namespace=namespace)
    urllib.request.urlopen = lambda *_a, **_kw: (_ for _ in ()).throw(
        AssertionError("HTTP forbidden")
    )
    importlib.import_module("robot_application_toolkit.client").urlopen = urllib.request.urlopen
    try:
        assert owner.info()["joint_names"] == list(model.names)
        assert not owner.query_state()["enabled"]
        from robot_application_toolkit.console_control import ConsoleControl

        teaching = ConsoleControl(owner, "sim")
        try:
            key = teaching.acquire(interlock_confirmed=True)
            assert not owner.query_state()["enabled"]
            teaching.execute(key, "enable")
            assert owner.query_state()["enabled"]
            target = list(owner.query_state()["positions"])
            target[0] += 0.02
            interrupted = owner.movej(target, duration=4)
            # A vanished browser cannot renew its teaching session through the backend watchdog.
            deadline = time.monotonic() + 4
            while teaching.snapshot()["active"] or teaching.snapshot()["stopping"]:
                assert time.monotonic() < deadline
                time.sleep(0.03)
            assert "expired" in teaching.snapshot()["fault"]
            assert not owner.query_state()["control_lease"]["active"]
            assert owner.motion(interrupted["id"])["status"] == "cancelled"
            deadline = time.monotonic() + 1
            while owner.state()["control_lease"]["active"]:
                assert time.monotonic() < deadline
                time.sleep(0.02)
            assert teaching.acknowledge()["motion_resumed"] is False
            key = teaching.acquire(interlock_confirmed=True)
            teaching.execute(key, "disable")
            teaching.stop()
            assert teaching.snapshot()["fault"] is None
            assert not owner.query_state()["control_lease"]["active"]
        finally:
            teaching.close()
        expect_error(owner.enable, "CONTROL_REQUIRED")
        owner.acquire_control("ros_test", ttl_s=10)
        expect_error(lambda: outsider.acquire_control("contender"), "another control")
        outsider.control_token = "invalid"
        expect_error(outsider.enable, "exclusive")
        outsider.control_token = None
        owner.enable()  # Explicit simulation-only operation.
        original_frames = owner.frames()
        owner.configure_frames(tool=original_frames["tool"], reference=original_frames["reference"])
        if args.model == "piper":
            original = owner.settings()
            updated = owner.configure_settings(
                {"motion.stream_timeout": 0.3}, revision=original["revision"]
            )
            expect_error(
                lambda: owner.configure_settings(
                    {"motion.stream_timeout": 0.4}, revision=original["revision"]
                ),
                "refresh",
            )
            owner.configure_settings(
                {"motion.stream_timeout": original["values"]["motion.stream_timeout"]},
                revision=updated["revision"],
            )
        else:
            expect_error(owner.settings, "UNSUPPORTED_CAPABILITY")
        target = list(owner.query_state()["positions"])
        target[0] += 0.02
        motion = owner.movej(target, duration=0.8)
        result = owner.wait(motion, timeout=3)
        assert result["status"] == "succeeded"
        target[0] += 0.02
        motion = owner.movej(target, duration=1)
        request_id = owner.last_request_id
        with owner.fork(timeout=1) as cleanup:
            assert cleanup.control_token == owner.control_token
            assert cleanup.server_instance == owner.server_instance
            cleanup.stop()
            assert cleanup.motion(motion["id"])["status"] == "cancelled"
        status = owner.request_status(request_id)
        assert status["success"]

        # A lost response remains unknown, without retry. Read-only result lookup recovers it.
        calls = []
        original_stop = controller.stop

        def delayed_stop():
            calls.append(True)
            result = original_stop()
            time.sleep(0.2)
            return result

        controller.stop = delayed_stop
        expect_error(lambda: owner._request("POST", "stop", timeout=0.05), "result unknown")
        lost_id = owner.last_request_id
        time.sleep(0.25)
        assert owner.request_status(lost_id)["success"]
        assert calls == [True]
        controller.stop = original_stop

        outsider.stop()  # External stop revokes the owner's lease.
        expect_error(lambda: owner.movej(target, duration=1), "exclusive")
        owner.control_token = None
        owner.acquire_control("expiry_test", ttl_s=0.5)
        deadline = time.monotonic() + 2
        while time.monotonic() < deadline and not controller.state()["control_lease"]["expired"]:
            time.sleep(0.02)
        assert controller.state()["control_lease"]["expired"]
        expect_error(lambda: owner.movej(target, duration=1), "exclusive")

        old_instance = owner.server_instance
        bridge.close()
        bridge = bridge_type(controller, namespace=namespace)
        assert bridge._control_server.dispatcher.instance != old_instance
        expect_error(owner.stop, "restarted")
        print(
            json.dumps(
                {
                    "model": args.model,
                    "backend": "sim",
                    "ros_transactions": "passed",
                    "http_calls": 0,
                }
            )
        )
    finally:
        owner.close()
        outsider.close()
        bridge.close()
        controller.close()


if __name__ == "__main__":
    main()
