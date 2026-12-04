"""Bind station inventory and shared node configuration without owning devices."""

import json
import os

from robot_runtime_common.parameters import ParameterSpec


def station_parameters(node, deployment, mode, *, config_file=None, specs=None):
    """Inventory identity/mode are fixed; settings use normal ROS parameter precedence."""
    from robot_status_redis.parameters import configure

    return configure(
        node,
        {
            "station_id": ParameterSpec(
                deployment["station_id"], choices=(deployment["station_id"],)
            ),
            "mode": ParameterSpec(mode, choices=(mode,)),
            **(specs or {}),
        },
        config_file=config_file,
    )


def camera_parameters(config, sensor, mode, config_file):
    """Map site inventory into generic camera parameters, with no credential values."""
    from robot_runtime_common import ConfigManager

    from .deployment import camera_topic, health_topic

    parameters = {
        "config_file": str(config_file),
        "camera_name": sensor["id"],
        "mode": mode,
        "frame_id": sensor["frame_id"],
        "ros_topic_name": camera_topic(config, sensor["id"]),
        "health_topic": health_topic(config, sensor["id"]),
        "config_defaults": json.dumps({"publish_hz": float(sensor["publish_hz"])}),
        "freshness_s": float(config["freshness_s"]),
        "startup_timeout_s": float(config["startup_timeout_s"]),
    }
    if sensor["kind"] == "rtsp":
        parameters["env_prefix"] = sensor.get("env_prefix", "INDUSTRY_CV_CAMERA")
        if "path" in sensor:
            parameters["rtsp_path"] = sensor["path"]
    else:
        parameters["device_env"] = sensor.get("device_env", "INDUSTRY_CV_USB_DEVICE")
        for field in ("width", "height", "fps"):
            if field in sensor.get("capture", {}):
                value = sensor["capture"][field]
                parameters["capture_" + field] = float(value) if field == "fps" else int(value)
    configured = ConfigManager(config_file, expand_environment=False).node_parameters(
        "/" + config["station_id"] + "/camera_" + sensor["id"]
    )
    overrides = {**sensor.get("parameters", {}), **configured}
    for key in ("config_file", "camera_name", "mode", "frame_id", "ros_topic_name", "health_topic"):
        if key in overrides and overrides[key] != parameters[key]:
            raise ValueError(f"camera {key} must match its station inventory declaration")
    parameters.update(overrides)
    return parameters


def camera_environment(parameters):
    """LaunchContext snapshots its environment before env files are loaded in build()."""
    keys = [parameters.get("device_env"), parameters.get("rtsp_url_env")]
    if parameters.get("env_prefix"):
        keys += [
            parameters["env_prefix"] + suffix
            for suffix in ("_HOST", "_USERNAME", "_PASSWORD", "_PORT", "_PATH")
        ]
    return {key: os.environ[key] for key in keys if key and key in os.environ}
