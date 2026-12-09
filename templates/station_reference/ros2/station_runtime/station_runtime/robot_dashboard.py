"""Resolve an independent robot dashboard client, without importing a controller."""

import re

from .deployment import resolve_dependency


def command(config, robot_id, mode, manifest, port):
    if not re.fullmatch(r"[0-9]{1,5}", str(port)) or not 1 <= int(port) <= 65535:
        raise ValueError("dashboard_port must be an integer within 1..65535")
    port = int(port)
    if port in [
        config["dashboard"]["port"],
        *(r["ports"][mode] for r in config["robots"] if "ports" in r),
    ]:
        raise ValueError("dashboard_port overlaps a configured controller or station port")
    robot = next(r for r in config["robots"] if r["id"] == robot_id)
    client = robot.get("dashboard")
    if not client:
        raise ValueError(f"robot {robot_id} has no dashboard configured")
    root = resolve_dependency(manifest, robot["dependency"])
    python = root / robot.get("python", ".venv/bin/python")
    if not python.is_file():
        raise ValueError(f"install the declared environment for {robot['dependency']}")
    destination = (
        ["--namespace", robot["namespace"]]
        if client.get("transport") == "ros"
        else ["--controller-url", f"http://127.0.0.1:{robot['ports'][mode]}"]
    )
    return root, [
        str(python),
        "-m",
        client["module"],
        *destination,
        "--host",
        client.get("host", "127.0.0.1"),
        "--port",
        str(port),
    ]
