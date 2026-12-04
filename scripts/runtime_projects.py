"""Resolve reusable runtime packages through the site's dependency manifest."""

import argparse
import json

from dependencies import ROOT, resolve


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "--ros", action="store_true", help="colcon base paths, including interfaces"
    )
    parser.add_argument(
        "--vision", action="store_true", help="also install optional camera ROS package"
    )
    args = parser.parse_args()
    items = json.loads((ROOT / "config/dependencies.json").read_text())["dependencies"]
    roots = {item["name"]: resolve(item) for item in items}
    toolkit = roots["robot_application_toolkit"] / "ros2"
    if args.ros:
        print(toolkit)
        print(roots["industry_cv"] / "ros2")
    else:
        for package in ("robot_runtime_common", "robot_status_redis"):
            print(toolkit / package)
        if args.vision:
            print(roots["industry_cv"] / "ros2" / "industry_cv_ros")


if __name__ == "__main__":
    main()
