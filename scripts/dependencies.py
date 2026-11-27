#!/usr/bin/env python3
"""Read-only dependency discovery; never clones, installs or starts controllers."""

import argparse
import json
import os
import subprocess
from pathlib import Path

ROOT = Path(__file__).resolve().parents[1]


def resolve(item, root=ROOT, environ=None):
    environ = os.environ if environ is None else environ
    override = environ.get(item["env"])
    if override:
        path = Path(override).expanduser()
        return path.resolve() if path.is_absolute() else (root / path).resolve()
    submodule = root / item["submodule_path"]
    # An empty, uninitialized submodule directory must not hide the local checkout.
    if (submodule / ".git").exists():
        return submodule.resolve()
    return (root / item["local_path"]).resolve()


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
