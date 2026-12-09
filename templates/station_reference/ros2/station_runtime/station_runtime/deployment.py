"""Portable deployment configuration; parsing never opens devices or starts processes."""

import json
import math
import os
import re
import shlex
from pathlib import Path

NAME = re.compile(r"[A-Za-z][A-Za-z0-9_]*")
NAMESPACE = re.compile(r"/[A-Za-z][A-Za-z0-9_]*(/[A-Za-z][A-Za-z0-9_]*)*")


def load_deployment(path):
    from robot_runtime_common import ConfigManager

    # Robot command placeholders are expanded after that robot's env files are loaded.
    value = ConfigManager(path, expand_environment=False).get_all()
    if value.get("schema_version") != 1 or not NAME.fullmatch(value.get("station_id", "")):
        raise ValueError("invalid deployment schema/station_id")
    domain = value.get("ros_domain_id", 42)
    if type(domain) is not int or not 0 <= domain <= 232:
        raise ValueError("ros_domain_id must be an integer within 0..232")
    for key in ("startup_timeout_s", "freshness_s"):
        number = value.get(key)
        if type(number) not in (int, float) or not math.isfinite(number) or number <= 0:
            raise ValueError(f"invalid {key}")
    dashboard = value["dashboard"]
    services = value.get("services", {})
    if not isinstance(services, dict) or not isinstance(
        services.get("robot_status_redis", {}), dict
    ):
        raise ValueError("services must contain a robot_status_redis mapping")
    if type(services.get("robot_status_redis", {}).get("enabled", False)) is not bool:
        raise ValueError("robot_status_redis.enabled must be boolean")
    module = value.get("application_module")
    if module is not None and (
        not isinstance(module, str) or not re.fullmatch(r"[A-Za-z_][\w.]*", module)
    ):
        raise ValueError("invalid application module")
    if dashboard["host"] != "127.0.0.1":
        raise ValueError("dashboard currently supports loopback access only")
    ports = [dashboard["port"]]
    identifiers = ["dashboard", "status_store"]
    namespaces = []
    for kind in ("sensors", "robots"):
        if not isinstance(value[kind], list) or not value[kind]:
            raise ValueError(f"declare at least one {kind} entry")
        for item in value[kind]:
            if not NAME.fullmatch(item.get("id", "")):
                raise ValueError("invalid component id")
            identifiers.append(item["id"])
            if kind == "sensors":
                if not isinstance(item.get("parameters", {}), dict):
                    raise ValueError("sensor parameters must be a mapping")
                if item.get("kind") not in {"rtsp", "usb"}:
                    raise ValueError("unsupported camera kind")
                if not NAME.fullmatch(item.get("frame_id", "")):
                    raise ValueError("camera requires an optical frame_id")
                if not 0 < item.get("publish_hz", 0) <= 30:
                    raise ValueError("camera publish_hz must be within (0, 30]")
            else:
                if not NAMESPACE.fullmatch(item.get("namespace", "")):
                    raise ValueError("invalid robot namespace")
                namespaces.append(item["namespace"])
                environment = item.get("environment", {})
                if not isinstance(environment, dict) or any(
                    not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key) or not isinstance(val, str)
                    for key, val in environment.items()
                ):
                    raise ValueError("controller environment must map variable names to strings")
                if "ROS_DOMAIN_ID" in environment:
                    raise ValueError("ROS_DOMAIN_ID is station-owned, not a per-robot setting")
                if not re.fullmatch(r"[A-Za-z_][\w.]*", item.get("module", "")):
                    raise ValueError("invalid controller module")
                client = item.get("dashboard")
                if client is not None:
                    if not isinstance(client, dict) or not re.fullmatch(
                        r"[A-Za-z_][\w.]*", client.get("module", "")
                    ):
                        raise ValueError("robot dashboard requires a valid module")
                    if client.get("host", "127.0.0.1") != "127.0.0.1":
                        raise ValueError("robot dashboard currently supports loopback access only")
                if client and client.get("transport", "http") not in {"http", "ros"}:
                    raise ValueError("unsupported robot dashboard transport")
                for mode in ("sim", "hardware"):
                    if "ports" in item:
                        ports.append(item["ports"][mode])
                    args = item["arguments"][mode]
                    if not isinstance(args, list) or not all(isinstance(a, str) for a in args):
                        raise ValueError("controller arguments must be a string array")
                    if "--launch-driver" in args:
                        raise ValueError(
                            "auto-enabling driver startup is not part of station bringup"
                        )
    if len(set(identifiers)) != len(identifiers) or len(set(namespaces)) != len(namespaces):
        raise ValueError("duplicate component id or robot namespace")
    if any(type(p) is not int or not 1 <= p <= 65535 for p in ports):
        raise ValueError("invalid component port")
    for mode in ("sim", "hardware"):
        selected = [
            dashboard["port"],
            *(r["ports"][mode] for r in value["robots"] if "ports" in r),
        ]
        if len(set(selected)) != len(selected):
            raise ValueError("component ports overlap")
    return value


def resolve_dependency(manifest_path, name, environ=None):
    """Use the site's dependency manifest, including explicit environment overrides."""
    from .dependencies import resolve

    path = Path(manifest_path).expanduser().resolve()
    data = json.loads(path.read_text())
    item = next((d for d in data["dependencies"] if d["name"] == name), None)
    if item is None:
        raise ValueError(f"dependency is not declared: {name}")
    return resolve(item, path.parent.parent, environ)


def load_environment(files, root):
    """Read KEY=value files without shell execution; existing environment wins."""
    for name in files:
        path = Path(root) / name
        if not path.is_file():
            continue
        for line in path.read_text().splitlines():
            tokens = shlex.split(line, comments=True)
            if not tokens:
                continue
            if tokens[0] == "export":
                tokens = tokens[1:]
            if len(tokens) != 1 or "=" not in tokens[0]:
                raise ValueError("environment file must contain KEY=value lines")
            key, value = tokens[0].split("=", 1)
            if not re.fullmatch(r"[A-Za-z_][A-Za-z0-9_]*", key):
                raise ValueError("invalid environment variable name")
            os.environ.setdefault(key, value)


def camera_topic(config, camera_id):
    return f"/{config['station_id']}/cameras/{camera_id}/image_raw"


def health_topic(config, component_id):
    return f"/{config['station_id']}/components/{component_id}/health"
