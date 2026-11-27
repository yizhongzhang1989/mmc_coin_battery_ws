from station_runtime.config import StationConfig
from station_runtime.runtime import StationRuntime, TaskSpec

TASKS = (
    TaskSpec("self_check", True, "配置及机器人反馈诊断；不代表运动就绪"),
    TaskSpec("board_to_board", False, "计划：载料板到目标板的独立搬运实验"),
    TaskSpec("battery_install", False, "计划：从载料板取电池并装入电路板"),
)


def create_runtime(config: StationConfig) -> StationRuntime:
    return StationRuntime(config, TASKS)
