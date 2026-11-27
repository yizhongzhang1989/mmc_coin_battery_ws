import argparse
import json
from importlib.resources import files

from station_runtime.config import StationConfig

from .application import create_runtime


def main(argv=None):
    parser = argparse.ArgumentParser(description="MMC 工位本地诊断与任务计划")
    parser.add_argument("--config", help="显式 JSON 配置；默认使用包内 offline.json")
    sub = parser.add_subparsers(dest="command", required=True)
    sub.add_parser("self-check")
    sub.add_parser("catalog")
    plan = sub.add_parser("plan")
    plan.add_argument("task", choices=["board_to_board", "battery_install"])
    run = sub.add_parser("run")
    run.add_argument("task")
    run.add_argument("--request-id")
    args = parser.parse_args(argv)
    try:
        if args.config:
            config = StationConfig.load(args.config)
        else:
            config = StationConfig.from_dict(
                json.loads(
                    files("mmc_coin_battery_station").joinpath("data/offline.json").read_text()
                )
            )
        runtime = create_runtime(config)
        if args.command == "catalog":
            output = runtime.catalog()
        elif args.command == "plan":
            output = json.loads(
                files("mmc_coin_battery_station").joinpath(f"data/{args.task}.json").read_text()
            )
        else:
            if config.mode != "mock":
                raise ValueError("CLI 自检仅用于 mock；ROS 反馈诊断请使用 ROS self_check 服务")
            task = "self_check" if args.command == "self-check" else args.task
            output = runtime.execute(task, getattr(args, "request_id", None))
        print(json.dumps(output, ensure_ascii=False, indent=2, allow_nan=False))
        return (
            0
            if not isinstance(output, dict) or output.get("state", "succeeded") == "succeeded"
            else 2
        )
    except (ValueError, OSError) as exc:
        print(json.dumps({"code": "INVALID_INPUT", "message": str(exc)}, ensure_ascii=False))
        return 2


if __name__ == "__main__":
    raise SystemExit(main())
