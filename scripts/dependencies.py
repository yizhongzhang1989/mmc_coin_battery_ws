#!/usr/bin/env python3
"""Read-only dependency discovery; never clones, installs or starts controllers."""

import argparse
import json
import subprocess
import sys
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]
sys.path.insert(0, str(ROOT / "templates/station_reference/ros2/station_runtime"))
from station_runtime.dependencies import resolve as resolve_path  # noqa: E402


def resolve(item, root=ROOT, environ=None):
    return resolve_path(item, root, environ)


def git(path, *args):
    result = subprocess.run(["git", "-C", str(path), *args], capture_output=True, text=True)
    return result.stdout.strip() if result.returncode == 0 else None


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--require-all", action="store_true")
    args = parser.parse_args()
    manifest = json.loads((ROOT / "config/dependencies.json").read_text())
    result = []
    for item in manifest["dependencies"]:
        path = resolve(item)
        available = (path / item["python_project"] / "pyproject.toml").is_file()
        head = git(path, "rev-parse", "HEAD") if available else None
        dirty = git(path, "status", "--porcelain") if available else None
        result.append(
            {
                "name": item["name"],
                "path": str(path),
                "available": available,
                "head": head,
                "dirty": bool(dirty) if dirty is not None else None,
                "matches_observed_commit": head == item["observed_commit"],
            }
        )
    print(json.dumps(result, ensure_ascii=False, indent=2))
    return 1 if args.require_all and not all(r["available"] for r in result) else 0


if __name__ == "__main__":
    raise SystemExit(main())
