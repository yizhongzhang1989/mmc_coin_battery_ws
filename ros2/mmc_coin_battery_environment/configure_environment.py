"""Read station configuration for ROS environment hooks; never import a driver."""

import json
import os
import shlex
import sys
from pathlib import Path

import station_runtime
from station_runtime.dependencies import resolve


def station_environment(prefix, environ):
    share = Path(prefix) / "share/mmc_coin_battery_environment"
    explicit_root = environ.get("MMC_STATION_ROOT")
    candidate = (
        Path(explicit_root).expanduser()
        if explicit_root
        else Path(prefix) / (share / "workspace_path.txt").read_text().strip()
    ).resolve()
    root = candidate if (candidate / "config/dependencies.json").is_file() else None
    if explicit_root and root is None:
        raise ValueError("MMC_STATION_ROOT must contain config/dependencies.json")
    default_config = root / "config/workstation.json" if root else share / "config/workstation.json"
    config = Path(environ.get("MMC_STATION_CONFIG") or default_config).expanduser().resolve()
    configured = json.loads(config.read_text()).get("ros_domain_id", 42)
    domain = environ.get("ROS_DOMAIN_ID") or configured
    if isinstance(domain, bool) or not str(domain).isdigit() or not 0 <= int(domain) <= 232:
        raise ValueError("Station ROS_DOMAIN_ID must be an integer within 0..232")
    defaults = {
        "MMC_STATION_CONFIG": str(config),
        "ROS_DOMAIN_ID": str(int(domain)),
        "RMW_IMPLEMENTATION": "rmw_cyclonedds_cpp",
        "OPENBLAS_NUM_THREADS": "1",
        "OMP_NUM_THREADS": "1",
        "MKL_NUM_THREADS": "1",
        "CYCLONEDDS_URI": (
            Path(station_runtime.__file__).resolve().parent / "data/cyclonedds.xml"
        ).as_uri(),
        "MMC_STATION_PYTHON": sys.executable,
        "PIPER_CONFIG_DIR": str(share / "piper_config"),
    }
    if root:
        defaults["MMC_STATION_ROOT"] = str(root)
        manifest = Path(environ.get("MMC_DEPENDENCIES_FILE") or root / "config/dependencies.json")
        manifest = manifest.expanduser().resolve()
        defaults["MMC_DEPENDENCIES_FILE"] = str(manifest)
        dependencies = json.loads(manifest.read_text())["dependencies"]
        piper = next(item for item in dependencies if item["name"] == "piper_control")
        piper_root = resolve(piper, manifest.parent.parent, environ)
        defaults["PIPER_CONFIG_DIR"] = str(piper_root / "config")
        for name in (".venv-vision", ".venv"):
            python = root / name / "bin/python"
            if python.is_file():
                defaults["MMC_STATION_PYTHON"] = str(python)
                break
    return {key: environ.get(key) or value for key, value in defaults.items()}


def main():
    values = station_environment(Path(sys.argv[1]).resolve(), os.environ)
    for key, value in values.items():
        print(f"export {key}={shlex.quote(value)}")


if __name__ == "__main__":
    main()
