"""Composable ROS launch stages; each child process stays owned by ROS launch."""

import os
import sys
from pathlib import Path


def description(stage, default_config):
    from launch import LaunchDescription
    from launch.actions import DeclareLaunchArgument, OpaqueFunction

    defaults = {
        "config": default_config,
        "mode": "sim",
        "python": os.getenv("MMC_STATION_PYTHON", sys.executable),
        "dependencies": os.getenv("MMC_DEPENDENCIES_FILE", ""),
        "workspace": os.getenv("MMC_STATION_ROOT", ""),
        "id": "",
    }
    if stage in {"robot", "robots", "robot_dashboard"}:
        defaults["dashboard_port"] = ""
    return LaunchDescription(
        [
            *(DeclareLaunchArgument(k, default_value=v) for k, v in defaults.items()),
            OpaqueFunction(function=lambda context: build(context, stage)),
        ]
    )


def build(context, stage):
    from launch.actions import ExecuteProcess, LogInfo, RegisterEventHandler
    from launch.event_handlers import OnProcessExit
    from launch.substitutions import LaunchConfiguration
    from launch_ros.actions import Node

    from .deployment import load_deployment, load_environment
    from .node_parameters import camera_environment, camera_parameters

    options = {
        k: LaunchConfiguration(k).perform(context)
        for k in ("config", "mode", "python", "dependencies", "workspace", "id")
    }
    if options["mode"] not in {"sim", "hardware"}:
        raise ValueError("mode must be sim or hardware")
    config = load_deployment(options["config"])
    dashboard_port = ""
    if stage in {"robot", "robots", "robot_dashboard"}:
        dashboard_port = LaunchConfiguration("dashboard_port").perform(context)
    status_service = config.get("services", {}).get("robot_status_redis", {})
    status_enabled = status_service.get("enabled", False)
    domain = os.getenv("ROS_DOMAIN_ID", str(config.get("ros_domain_id", 42)))
    prefix = f"{config['station_id']}_{options['mode']}_domain_{domain}"
    environment = {
        "ROS_DOMAIN_ID": domain,
        "ROBOT_CONFIG_FILE": str(Path(options["config"]).resolve()),
        "ROBOT_REDIS_PREFIX": prefix,
        "ROBOT_PARAMETER_STORE": "redis" if status_enabled else "none",
        "ROBOT_STATE_STORE": "redis" if status_enabled else "none",
    }
    if stage in {"camera", "robot", "robot_dashboard"}:
        if not options["id"]:
            raise ValueError("individual component launch requires id:=COMPONENT_ID")
        stage = {"camera": "sensors", "robot": "robots", "robot_dashboard": "robot_dashboard"}[
            stage
        ]
    common = ["--config", options["config"], "--mode", options["mode"]]

    def process(module, arguments, name):
        return ExecuteProcess(
            cmd=[options["python"], "-m", "station_runtime." + module, *common, *arguments],
            name=name,
            output="screen",
            additional_env=environment,
            sigterm_timeout="8",
            sigkill_timeout="3",
        )

    def gate(phase):
        return process("ros_readiness", ["--stage", phase], "wait_for_" + phase)

    def failed(event, _context):
        if not _context.is_shutdown:
            raise RuntimeError(
                f"station component exited ({event.returncode}); stopping owned launch"
            )
        return []

    def owned(node):
        return [RegisterEventHandler(OnProcessExit(target_action=node, on_exit=failed)), node]

    def dashboard():
        # A dashboard is a command client. Its exit must not own robot lifetime.
        actions = [
            process(
                "ros_dashboard",
                ["--workspace", options["workspace"], "--dependencies", options["dependencies"]],
                "station_dashboard",
            )
        ]
        if config.get("application_module"):
            actions += owned(
                ExecuteProcess(
                    cmd=[options["python"], "-m", config["application_module"], *common],
                    name="station_application",
                    output="screen",
                    additional_env=environment,
                )
            )
        return actions

    def sensors():
        actions = []
        selected = [s for s in config["sensors"] if not options["id"] or s["id"] == options["id"]]
        if not selected:
            raise ValueError("unknown sensor id")
        for sensor in selected:
            if options["mode"] == "hardware":
                load_environment(sensor.get("env_files", []), options["workspace"])
            parameters = camera_parameters(config, sensor, options["mode"], options["config"])
            actions += owned(
                Node(
                    package="industry_cv_ros",
                    executable="camera_node_" + sensor["kind"],
                    name="camera_" + sensor["id"],
                    namespace="/" + config["station_id"],
                    prefix=[options["python"]],
                    parameters=[parameters],
                    output="screen",
                    sigterm_timeout="12",
                    sigkill_timeout="3",
                    additional_env={**environment, **camera_environment(parameters)},
                )
            )
            actions += owned(
                process("ros_device", ["--id", sensor["id"]], sensor["id"] + "_discovery")
            )
        return actions

    def robots():
        if not options["dependencies"]:
            raise ValueError("source the station environment or set dependencies:=MANIFEST")
        selected = [r for r in config["robots"] if not options["id"] or r["id"] == options["id"]]
        if not selected:
            raise ValueError("unknown robot id")
        return [
            action
            for robot in selected
            for action in (
                owned(
                    process(
                        "robot_process",
                        ["--dependencies", options["dependencies"], "--id", robot["id"]],
                        robot["id"],
                    )
                )
                + owned(process("ros_device", ["--id", robot["id"]], robot["id"] + "_discovery"))
            )
        ] + robot_dashboards()

    def robot_dashboards():
        from .robot_dashboard import command

        if not dashboard_port:
            return []
        if not options["dependencies"]:
            raise ValueError("source the station environment or set dependencies:=MANIFEST")
        selected = [r for r in config["robots"] if not options["id"] or r["id"] == options["id"]]
        if not selected:
            raise ValueError("unknown robot id")
        if len(selected) != 1:
            raise ValueError("dashboard_port requires a single robot; select id:=ROBOT_ID")
        clients = []
        for robot in selected:
            root, argv = command(
                config, robot["id"], options["mode"], options["dependencies"], dashboard_port
            )
            # A client has no controller ownership: failure/exit does not stop the arm.
            clients.append(
                ExecuteProcess(
                    cmd=argv,
                    cwd=str(root),
                    name=robot["id"] + "_dashboard",
                    output="screen",
                    additional_env=environment,
                )
            )
        return clients

    def status():
        if not status_enabled:
            raise ValueError(
                "services.robot_status_redis.enabled must be true to launch status service"
            )
        state_root = Path(os.getenv("XDG_STATE_HOME", str(Path.home() / ".local/state")))
        parameters = {
            "config_file": str(Path(options["config"]).resolve()),
            "config_key": "services.robot_status_redis",
            "mode": options["mode"],
            "auto_save_file_path": str(state_root / "robot_status" / prefix / "parameters.json"),
            "web_port": 0,
            **{k: v for k, v in status_service.items() if k != "enabled"},
        }
        # Mode is a launch identity, never selected by a saved parameter.
        parameters["mode"] = options["mode"]
        return owned(
            Node(
                package="robot_status_redis",
                executable="robot_status_redis",
                name="status_store",
                namespace="/" + config["station_id"],
                prefix=[options["python"]],
                parameters=[parameters],
                output="screen",
                additional_env=environment,
                remappings=[
                    (
                        "robot_status/health",
                        f"/{config['station_id']}/components/status_store/health",
                    )
                ],
            )
        )

    if stage != "all":
        return {
            "dashboard": dashboard,
            "robot_dashboard": robot_dashboards,
            "sensors": sensors,
            "robots": robots,
            "status": status,
        }[stage]()
    if options["id"]:
        raise ValueError("aggregate bringup must include the complete configured station")
    phases = (["infrastructure"] if status_enabled else []) + ["sensors", "robots"]
    gates = {phase: gate(phase) for phase in phases}

    def advance(phase):
        def callback(event, launch_context):
            if launch_context.is_shutdown:
                return []
            if event.returncode != 0:
                raise RuntimeError(f"{phase} readiness failed; later stages were not started")
            if phase == "infrastructure":
                return [
                    LogInfo(msg="START dashboard client"),
                    *dashboard(),
                    LogInfo(msg="STAGE sensors"),
                    *sensors(),
                    gates["sensors"],
                ]
            if phase == "sensors":
                return [LogInfo(msg="STAGE robots"), *robots(), gates["robots"]]
            return [LogInfo(msg="STATION READY (connected; no enable or motion requested)")]

        return callback

    return [
        *(
            RegisterEventHandler(OnProcessExit(target_action=gates[p], on_exit=advance(p)))
            for p in phases
        ),
        LogInfo(msg="STAGE " + phases[0]),
        *(status() if status_enabled else [*dashboard(), *sensors()]),
        gates[phases[0]],
    ]
