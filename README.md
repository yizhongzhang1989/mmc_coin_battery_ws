# MMC 纽扣电池工位

本仓库是三层工业系统中的**第二层：单工位控制系统**。目标是从载料板取下纽扣电池并装入电路板；负责工位任务、传感器数据、工件状态和一台或多台机器人的协同。

首版是可运行的工程骨架：离线自检、ROS 2 状态订阅、自检服务、任务结果、依赖管理和自动测试。**板到板搬运及生产装配尚未实现**，当前程序没有使能或运动指令出口。首个独立工位实验见 [板到板计划](plans/board_to_board.md)。

```mermaid
flowchart TB
    L1[第一层：厂级调度 / 信息系统] -->|任务与结果，协议待定| L2
    VS[VS Code 本地入口 / 未来 GPT 网关] --> L2
    L2[第二层：本仓库 工位编排] --> RAT[robot_application_toolkit 通用机器人工具]
    L2 --> CV[industry_cv 视觉工具]
    L2 -->|ROS 2 统一接口| L3[第三层：nero_control / piper_control]
    L3 --> Robots[机器人与末端执行器]
```

在仓库根目录运行（Python 3.10+，无需 ROS、相机或机器人）：

```bash
bash scripts/bootstrap.sh
.venv/bin/station-cli self-check
.venv/bin/station-cli catalog
.venv/bin/station-cli plan board_to_board
bash scripts/test.sh
python3 scripts/dependencies.py
```

`self-check` 使用明确标记为 mock 的反馈，只验证框架；`run board_to_board` 返回 `NOT_IMPLEMENTED` 并以非零退出。外部库不参与纯 Python 单元测试。

ROS 2 Humble 状态接入（先按依赖仓库说明单独启动控制器仿真）：

```bash
bash scripts/build_ros.sh
source scripts/env.sh
ros2 launch mmc_coin_battery_station station.launch.py
# 第二个终端也 source scripts/env.sh
ros2 topic echo /mmc_coin_battery/status
ros2 service call /mmc_coin_battery/self_check std_srvs/srv/Trigger '{}'
```

默认 ROS 配置订阅 `/nero/state` 和 `/robot/state`，不启动底层控制器。缺少配置机器人、反馈失效或控制器报错都会使自检失败；当前自检不判定使能、夹具、标定或生产就绪。

| 目录 | 职责 |
| --- | --- |
| `ros2/mmc_coin_battery_station/` | 本站任务目录、CLI、ROS 入口与可安装配置 |
| `templates/station_reference/` | 可抽取的通用运行参考包，本站直接依赖这一份实现 |
| `config/dependencies.json` | 相邻仓库路径、未来子模块路径及版本观察记录 |
| `recipes/`、`plans/` | 本站工艺需求和实验计划；不含猜测的运动目标 |
| `tests/` | 无 ROS 单元测试及独立 DDS 接入测试 |
| `.vscode/`、`scripts/` | 本地开发、构建、诊断入口 |

阅读 [架构](docs/architecture.md)、[接口](docs/contracts.md)、[开发与依赖](docs/development.md)、[测试](docs/testing.md)、[实施路线](plans/roadmap.md)、[复用模板](templates/station_reference/README.md)。

初始验证：35 项核心测试、1 项 DDS 测试、ROS 构建和独立 wheel 安装通过，详见 [验证记录](docs/validation.md)。
