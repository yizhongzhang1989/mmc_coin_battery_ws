"""An owned native Redis instance for integration tests; never uses a shared database."""

import os
import shutil
import socket
import subprocess
import time

import pytest


@pytest.fixture
def local_redis(tmp_path):
    import redis

    executable = os.getenv("ROBOT_TEST_REDIS_SERVER") or shutil.which("redis-server")
    if not executable:
        pytest.fail(
            "Install redis-server or set ROBOT_TEST_REDIS_SERVER for the ROS integration gate"
        )
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        port = sock.getsockname()[1]
    with (tmp_path / "redis.log").open("w") as log:
        process = subprocess.Popen(
            [
                executable,
                "--bind",
                "127.0.0.1",
                "--port",
                str(port),
                "--save",
                "",
                "--appendonly",
                "no",
                "--dir",
                str(tmp_path),
            ],
            stdout=log,
            stderr=subprocess.STDOUT,
        )
    try:
        deadline = time.monotonic() + 5
        client = redis.Redis(host="127.0.0.1", port=port, socket_timeout=0.2)
        while time.monotonic() < deadline:
            assert process.poll() is None, (tmp_path / "redis.log").read_text()
            try:
                if client.ping():
                    break
            except redis.RedisError:
                time.sleep(0.02)
        else:
            pytest.fail("Native Redis startup timed out")
        yield port
    finally:
        if process.poll() is None:
            process.terminate()
            process.wait(timeout=5)
