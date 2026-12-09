"""Two same-model controllers, independent dashboard process, real isolated DDS."""

import asyncio
import json
import os
import signal
import socket
import subprocess
import time
import urllib.error
import urllib.request
import uuid
from contextlib import ExitStack
from pathlib import Path

import pytest

if os.environ.get("MMC_TEST_ROS") != "1":
    pytest.skip("explicit isolated ROS environment required", allow_module_level=True)

from robot_application_toolkit.ros_state import RosRobotClient

ROOT = Path(__file__).parents[2]
pytestmark = pytest.mark.ros


def wait_for(check, seconds=15):
    deadline = time.monotonic() + seconds
    while time.monotonic() < deadline:
        try:
            value = check()
            if value:
                return value
        except (OSError, RuntimeError):
            pass
        time.sleep(0.05)
    raise AssertionError("headless service did not reach expected state")


@pytest.mark.parametrize("model", ["piper", "nero"])
def test_same_model_namespaces_and_dashboard_have_independent_lifetimes(tmp_path, model):
    assert int(os.environ["ROS_DOMAIN_ID"]) not in (0, 42)
    dependency = ROOT / "third_party" / (model + "_control")
    python = dependency / ".venv/bin/python"
    namespace = "/headless_" + uuid.uuid4().hex
    processes = []
    ports = set()

    def port():
        while True:
            with socket.socket() as sock:
                sock.bind(("127.0.0.1", 0))
                value = sock.getsockname()[1]
            if value not in ports:
                ports.add(value)
                return value

    def launch(module, args):
        log = (tmp_path / f"process_{len(processes)}.log").open("w")
        env = dict(os.environ)
        toolkit = ROOT / "third_party/robot_application_toolkit/ros2/robot_application_toolkit"
        env["PYTHONPATH"] = str(toolkit) + ":" + env.get("PYTHONPATH", "")
        env["PIPER_WORKSPACE"] = str(ROOT / "third_party/piper_control/vendor/Piper_workspace")
        process = subprocess.Popen(
            [str(python), "-m", module, *args],
            cwd=dependency,
            env=env,
            stdout=log,
            stderr=subprocess.STDOUT,
            start_new_session=True,
        )
        log.close()
        processes.append(process)
        return process

    def get(base, path="/api/state"):
        with urllib.request.urlopen(base + path, timeout=2) as response:
            return json.load(response)

    def post(base, path, body=None, token=None):
        headers = {"Content-Type": "application/json"}
        if token:
            headers["X-Control-Token"] = token
        request = urllib.request.Request(
            base + path,
            data=json.dumps(body or {}).encode(),
            headers=headers,
        )
        with urllib.request.urlopen(request, timeout=3) as response:
            return json.load(response)

    api_ports = [port(), port()]
    urls = [f"http://127.0.0.1:{p}" for p in api_ports]
    try:
        controllers = [
            launch(
                model + "_control",
                [
                    "--backend",
                    "sim",
                    "--ros",
                    "--ros-namespace",
                    namespace + "/" + name,
                    "--port",
                    str(p),
                ],
            )
            for name, p in zip(("a", "b"), api_ports)
        ]
        for url in urls:
            assert wait_for(lambda: get(url))["enabled"] is False
            with pytest.raises(urllib.error.HTTPError) as error:
                urllib.request.urlopen(url + "/", timeout=2)
            assert error.value.code == 404  # No dashboard is embedded in the controller.
        with ExitStack() as stack:
            a, b = [
                stack.enter_context(RosRobotClient(namespace=namespace + "/" + name))
                for name in ("a", "b")
            ]
            assert len(a.info()["joint_names"]) == len(b.info()["joint_names"])
            a.acquire_control("headless-test-a", 30)
            b.acquire_control("headless-test-b", 30)
            a.enable()
            assert wait_for(lambda: get(urls[0])["enabled"])
            assert get(urls[1])["enabled"] is False
            untouched = get(urls[1])["target_positions"]
            q = get(urls[0])["target_positions"]
            q[0] += 0.02
            dashboard_port = port()
            dashboard_url = f"http://127.0.0.1:{dashboard_port}"

            def start_dashboard():
                process = launch(
                    model + "_control.dashboard",
                    (
                        ["--namespace", namespace + "/a"]
                        if model == "piper"
                        else ["--controller-url", urls[0]]
                    )
                    + ["--port", str(dashboard_port)],
                )
                wait_for(lambda: get(dashboard_url))
                return process

            dashboard = start_dashboard()
            with urllib.request.urlopen(dashboard_url) as response:
                assert b"<html" in response.read().lower()
            with pytest.raises(urllib.error.HTTPError) as error:
                post(dashboard_url, "/api/movej", {"positions": q, "duration": 2}, b.control_token)
            assert error.value.code == 409  # A different arm's lease has no authority here.
            task = post(
                dashboard_url, "/api/movej", {"positions": q, "duration": 4}, a.control_token
            )
            dashboard.send_signal(signal.SIGINT)
            dashboard.wait(timeout=8)
            assert controllers[0].poll() is None and controllers[1].poll() is None
            assert a.motion(task["id"])["status"] == "running"
            a.stop()  # A ROS producer can stop a task submitted by the browser API producer.
            assert a.motion(task["id"])["status"] == "cancelled"
            assert get(urls[1])["enabled"] is False
            assert get(urls[1])["target_positions"] == untouched
            dashboard = start_dashboard()

            async def stream():
                from websockets.legacy.client import connect

                address = f"ws://127.0.0.1:{dashboard_port}/ws/control"
                async with connect(
                    address, extra_headers={"X-Control-Token": a.control_token}
                ) as ws:
                    await ws.send(json.dumps({"type": "joints", "positions": q}))
                    assert json.loads(await ws.recv())["accepted"]

            asyncio.run(stream())
            wait_for(lambda: get(urls[0])["mode"] == "idle")  # The controller owns stream expiry.
            assert get(urls[1])["target_positions"] == untouched
            assert not get(urls[1])["enabled"]
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=10)
                except subprocess.TimeoutExpired:
                    process.kill()
                    process.wait(timeout=3)
