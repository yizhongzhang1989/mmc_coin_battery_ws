"""Run an external ROS-enabled controller in its own dependency environment."""

import argparse
import os
from pathlib import Path

from .deployment import load_deployment, load_environment, resolve_dependency
from .processes import ComponentLock, require_available_port


def command(config, robot_id, mode, manifest):
    robot = next(r for r in config["robots"] if r["id"] == robot_id)
    if mode == "hardware":
        load_environment(robot.get("env_files", []), Path(manifest).resolve().parent.parent)
    root = resolve_dependency(manifest, robot["dependency"])
    python = root / robot.get("python", ".venv/bin/python")
    if not python.is_file():
        raise ValueError(f"install the declared environment for {robot['dependency']}")
    fields = {
        "backend": mode,
        "dependency_root": str(root),
        "namespace": robot["namespace"],
        **({"port": robot["ports"][mode]} if "ports" in robot else {}),
    }
    # Deployment-owned paths win over an inherited shell's previous controller checkout.
    for key, value in robot.get("environment", {}).items():
        os.environ[key] = value.format_map(fields)
    arguments = []
    for argument in robot["arguments"][mode]:
        if argument.startswith("${") and argument.endswith("}"):
            key = argument[2:-1]
            if not os.environ.get(key):
                raise ValueError(f"set {key} to the verified device configuration")
            arguments.append(os.environ[key])
        else:
            arguments.append(argument.format_map(fields))
    if "--ros" not in arguments or "--launch-driver" in arguments:
        raise ValueError("controller must expose ROS without auto-enabling driver startup")
    if "--backend" not in arguments or arguments[arguments.index("--backend") + 1] != mode:
        raise ValueError("controller backend must match the selected station mode")
    if (
        arguments.count("--ros-namespace") != 1
        or arguments.index("--ros-namespace") + 1 == len(arguments)
        or arguments[arguments.index("--ros-namespace") + 1] != robot["namespace"]
    ):
        raise ValueError("controller ROS namespace must match its station declaration")
    result = [str(python), "-m", robot["module"], *arguments]
    setup = robot.get("setup_script")
    if setup:
        script = root / setup
        if not script.is_file():
            raise ValueError("declared dependency setup script is missing")
        # Arguments are separate argv entries, never interpolated into shell code.
        result = [
            "bash",
            "-c",
            'station_domain_before="${ROS_DOMAIN_ID-}"; source "$1" || exit; '
            '[[ "${ROS_DOMAIN_ID-}" == "$station_domain_before" ]] || '
            '{ echo "Dependency setup changed station ROS_DOMAIN_ID" >&2; exit 2; }; '
            'shift; exec "$@"',
            "--",
            str(script),
            *result,
        ]
    return root, robot, result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--config", required=True)
    parser.add_argument("--dependencies", required=True)
    parser.add_argument("--id", required=True)
    parser.add_argument("--mode", choices=["sim", "hardware"], required=True)
    args = parser.parse_args()
    config = load_deployment(args.config)
    root, robot, argv = command(config, args.id, args.mode, args.dependencies)
    lock = ComponentLock(f"robot:{os.getenv('ROS_DOMAIN_ID', '0')}:{robot['namespace']}")
    if "ports" in robot:
        require_available_port("127.0.0.1", robot["ports"][args.mode])
    require_unused_namespace(robot["namespace"])
    # Keep the lock across exec, so manual and aggregate launches cannot duplicate this controller.
    lock.inherit()
    os.chdir(root)
    os.execvpe(argv[0], argv, os.environ)


def require_unused_namespace(namespace):
    """Detect an existing ROS controller before importing/connecting another one."""
    import time

    import rclpy
    from robot_runtime_common.parameters import ParameterSpec
    from robot_status_redis.parameters import configure

    rclpy.init()
    node = rclpy.create_node("controller_startup_preflight")
    parameters = configure(
        node,
        {
            "robot_namespace": ParameterSpec(namespace, choices=(namespace,)),
            "discovery_wait_s": ParameterSpec(1.5, minimum=0.5, maximum=30.0),
        },
    )
    try:
        deadline = time.monotonic() + parameters["discovery_wait_s"]
        while time.monotonic() < deadline:
            rclpy.spin_once(node, timeout_sec=0.1)
            if node.count_publishers(namespace + "/state"):
                raise RuntimeError("ROS controller already publishes in the configured namespace")
    except KeyboardInterrupt:
        raise SystemExit(130)
    finally:
        parameters.close()
        node.destroy_node()
        if rclpy.ok():
            rclpy.shutdown()


if __name__ == "__main__":
    main()
