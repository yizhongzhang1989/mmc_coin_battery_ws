"""Prepare explicitly rendered optical evidence for the browser report acceptance test."""

import argparse
import json
import runpy
import shutil
from pathlib import Path


def main():
    parser = argparse.ArgumentParser()
    parser.add_argument("--config", required=True)
    parser.add_argument("--feedback", required=True)
    parser.add_argument("--output", required=True)
    args = parser.parse_args()
    root = Path(__file__).parents[3]
    output = Path(args.output)
    fixture = runpy.run_path(str(root / "tests/vision/test_console_sessions.py"))
    fixture["test_native_toolkit_solves_distinct_virtual_views_and_emits_reports"](output)
    manifest = next((output / "sim").glob("*/session.json"))
    value = json.loads(manifest.read_text())
    config = json.loads(Path(args.config).read_text())
    state = json.loads(Path(args.feedback).read_text())
    value.update(
        name="36 个独立渲染视角 · 报告验收",
        robot_id="added_piper",
        camera_id="virtual_board",
        frames=state["frames"],
        setup_id="rendered_fixture",
        board_frame="rendered_board",
        solutions=[],
    )
    value["events"].append(
        {
            "kind": "test_fixture",
            "details": "independent optical rendering; not live hardware acquisition",
        }
    )
    for sample in value["samples"]:
        sample["before"]["frames"] = sample["after"]["frames"] = state["frames"]
        sample["source"] = {"kind": "rendered_acceptance_fixture"}
    destination = root / ".runtime/calibration_console" / config["station_id"] / "sim" / value["id"]
    shutil.copytree(manifest.parent, destination)
    (destination / "session.json").write_text(json.dumps(value, indent=2))
    print(json.dumps({"session": value["id"]}))


if __name__ == "__main__":
    main()
