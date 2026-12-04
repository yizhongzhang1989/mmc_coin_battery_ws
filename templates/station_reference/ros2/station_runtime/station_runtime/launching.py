"""Composable ROS launch stages; each child process stays owned by ROS launch."""

import os
import sys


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

    from .deployment import load_deployment

    options = {
        k: LaunchConfiguration(k).perform(context)
        for k in ("config", "mode", "python", "dependencies", "workspace", "id")
    }
    if options["mode"] not in {"sim", "hardware"}:
        raise ValueError("mode must be sim or hardware")
    config = load_deployment(options["config"])
    if stage in {"camera", "robot"}:
        if not options["id"]:
            raise ValueError("individual component launch requires id:=COMPONENT_ID")
        stage = {"camera": "sensors", "robot": "robots"}[stage]
    common = ["--config", options["config"], "--mode", options["mode"]]

    def process(module, arguments, name):
        return ExecuteProcess(
            cmd=[options["python"], "-m", "station_runtime." + module, *common, *arguments],
            name=name,
            output="screen",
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
        actions = owned(process("ros_dashboard", [], "station_dashboard"))
        if config.get("application_module"):
            actions += owned(
                ExecuteProcess(
                    cmd=[options["python"], "-m", config["application_module"], *common],
                    name="station_application",
                    output="screen",
                )
            )
        return actions

    def sensors():
        actions = []
        selected = [s for s in config["sensors"] if not options["id"] or s["id"] == options["id"]]
        if not selected:
            raise ValueError("unknown sensor id")
        for sensor in selected:
            actions += owned(
                process(
                    "ros_camera",
                    ["--id", sensor["id"], "--workspace", options["workspace"]],
                    sensor["id"],
                )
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
            for action in owned(
                process(
                    "robot_process",
                    ["--dependencies", options["dependencies"], "--id", robot["id"]],
                    robot["id"],
                )
            )
        ]

    if stage != "all":
        return {"dashboard": dashboard, "sensors": sensors, "robots": robots}[stage]()
    if options["id"]:
        raise ValueError("aggregate bringup must include the complete configured station")
    gates = {phase: gate(phase) for phase in ("dashboard", "sensors", "robots")}

    def advance(phase):
        def callback(event, launch_context):
            if launch_context.is_shutdown:
                return []
            if event.returncode != 0:
                raise RuntimeError(f"{phase} readiness failed; later stages were not started")
            if phase == "dashboard":
                return [LogInfo(msg="STAGE sensors"), *sensors(), gates["sensors"]]
            if phase == "sensors":
                return [LogInfo(msg="STAGE robots"), *robots(), gates["robots"]]
            return [LogInfo(msg="STATION READY (connected; no enable or motion requested)")]

        return callback

    return [
        *(
            RegisterEventHandler(OnProcessExit(target_action=gates[p], on_exit=advance(p)))
            for p in ("dashboard", "sensors", "robots")
        ),
        LogInfo(msg="STAGE dashboard"),
        *dashboard(),
        gates["dashboard"],
    ]
