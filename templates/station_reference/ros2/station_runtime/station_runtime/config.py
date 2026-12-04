"""Strict configuration contract shared by station implementations."""

import math
import re
from dataclasses import dataclass
from pathlib import Path

_NAME = re.compile(r"[a-zA-Z_][a-zA-Z0-9_]*\Z")
_NAMESPACE = re.compile(r"(?:/[a-zA-Z_][a-zA-Z0-9_]*)+\Z")


@dataclass(frozen=True)
class RobotConfig:
    robot_id: str
    namespace: str


@dataclass(frozen=True)
class StationConfig:
    station_id: str
    mode: str
    feedback_timeout_s: float
    robots: tuple[RobotConfig, ...]

    @classmethod
    def load(cls, path: str | Path) -> "StationConfig":
        from robot_runtime_common import ConfigManager

        data = ConfigManager(path, expand_environment=False).get_all()
        # Keep the strict station contract; allow the shared parameter sections beside it.
        return cls.from_dict(
            {
                key: value
                for key, value in data.items()
                if key not in {"shared", "nodes", "services", "paths"} and not key.startswith("/")
            }
        )

    @classmethod
    def from_dict(cls, data: dict) -> "StationConfig":
        required = {"schema_version", "station_id", "mode", "feedback_timeout_s", "robots"}
        if not isinstance(data, dict) or set(data) != required:
            raise ValueError(f"configuration must contain exactly {sorted(required)}")
        if type(data["schema_version"]) is not int or data["schema_version"] != 1:
            raise ValueError("unsupported schema_version")
        if not isinstance(data["station_id"], str) or not _NAME.fullmatch(data["station_id"]):
            raise ValueError("station_id must be a ROS-compatible name")
        if data["mode"] not in ("mock", "ros_observe"):
            raise ValueError("only mock and ros_observe modes are implemented")
        timeout = data["feedback_timeout_s"]
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("feedback_timeout_s must be finite and positive")
        if not isinstance(data["robots"], list) or not data["robots"]:
            raise ValueError("at least one robot must be configured")
        robots = []
        for item in data["robots"]:
            if not isinstance(item, dict) or set(item) != {"robot_id", "namespace"}:
                raise ValueError("robot requires robot_id and namespace")
            if not isinstance(item["robot_id"], str) or not _NAME.fullmatch(item["robot_id"]):
                raise ValueError("invalid robot_id")
            if not isinstance(item["namespace"], str) or not _NAMESPACE.fullmatch(
                item["namespace"]
            ):
                raise ValueError(
                    "robot namespace must be absolute, non-root, without trailing slash"
                )
            robots.append(RobotConfig(**item))
        if len({r.robot_id for r in robots}) != len(robots):
            raise ValueError("duplicate robot_id")
        if len({r.namespace for r in robots}) != len(robots):
            raise ValueError("each robot requires an independent namespace")
        if any(r.namespace == "/" + data["station_id"] for r in robots):
            raise ValueError("station and robot namespaces must differ")
        return cls(data["station_id"], data["mode"], float(timeout), tuple(robots))
