# MMC 纽扣电池工位

本仓库是三层工业系统中的**第二层：单工位控制系统**。目标是从载料板取下纽扣电池并装入电路板；负责工位任务、传感器数据、工件状态和一台或多台机器人的协同。

工位启动统一使用 ROS：**Redis 状态服务 → 所有传感器 → 所有机器人控制服务**；Dashboard 并行启动。
总入口 `bringup.launch.py` 根据前一阶段的真实就绪状态推进；另有独立的
`status.launch.py`、`dashboard.launch.py`、`sensors.launch.py`、`robots.launch.py`，以及按 ID 选择的
`camera.launch.py`、`robot.launch.py`。默认仿真，不自动使能或运动。

工位统一配置的唯一源码是 [`config/workstation.json`](config/workstation.json)，随仓库提交。
构建后 `source install/setup.bash`，launch 默认读取该文件；凭据留在被忽略的 `config/local/*.env`。
配置归属与安装方式见 [config/README.md](config/README.md)。

默认清单需要已运行的本机 Redis 服务器。相机直接启动 `industry_cv_ros` 的
`camera_node_rtsp` / `camera_node_usb`；所有节点的配置入口、参数保存与状态生命周期
见[统一节点配置](docs/node_configuration.md)。

```bash
git submodule update --init --recursive
bash scripts/bootstrap_vision.sh --robot
bash scripts/bootstrap_controllers.sh
bash scripts/build_ros.sh
source install/setup.bash
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=sim
```

工位构建包括 Piper 原生驱动、模型、消息包及 SpaceMouse 驱动和网页包；只需上述
一个 setup，不需要 source 子模块或临时构建目录。`scripts/env.sh` 保留为兼容入口，
构建后转发到同一 setup。
单独启动机械臂的命令与使能行为见[启动说明](docs/startup.md)。
模块自己的通用入口为 `ros2 launch piper_control control.launch.py`；支持
`backend`、`config` 和可选 `dashboard_port`，可脱离本站使用。
显式选择 `backend:=hardware` 会启动或复用原生驱动，一条命令完成机械臂服务启动；
仅附着已有驱动可设 `start_driver:=false`。
`robot.launch.py ... dashboard_port:=8090` 可同时启动控制服务与该机械臂的独立网页；
已有控制服务可用 `robot_dashboard.launch.py ... dashboard_port:=8090` 单独启动网页。
不指定 `dashboard_port` 就不启动机械臂 Dashboard。

Dashboard 默认在 `http://127.0.0.1:8098`，通过 ROS 读取相机和机器人状态，并提供
工位自检与保持请求。硬件配置、已有服务切换及 Piper 底层驱动冷启动限制详见[启动流程与全面检查](docs/startup.md)。

[相机标定控制台](docs/calibration_console.md) 是 dashboard 默认首页（也可访问 `/calibration`，设备总览在 `/devices`）：按动态 ROS 设备目录
选择机械臂与相机，查看 3D/板检测、显式示教、记录和重采位姿，并打开工具库原生报告。
多设备的标定按会话和安装批次逐步增加，不固定某一机械臂或相机组合。

新设备通过 `/<station_id>/devices` 声明标准 ROS 数据 topic；运行中的 dashboard 和
观察节点自动发现并订阅相机、普通传感器及机器人。现有驱动可使用只读声明适配器，
接入方式、QoS、冲突与数据失效语义见 [ROS 设备接入](docs/ros_devices.md)。标定命令、租约、设置和恢复通过原生 [ROS 控制事务](docs/ros_control.md)；
进度和验收范围见[统一框架计划](plans/ros_framework.md)。

主任务入口提供离线自检、ROS 2 状态订阅、自检服务、任务结果、依赖管理和自动测试。**本分支的板到板搬运及生产装配仍未实现**；`cam_calib` 分支另有需显式执行的真机标定采图入口，导入或启动观察程序不使能、不移动机器人。搬运开发保留在 `move_battery`；首个独立工位实验见 [板到板计划](plans/board_to_board.md)。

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

`self-check` 使用明确标记为 mock 的反馈，只验证框架；`run board_to_board` 返回 `NOT_IMPLEMENTED` 并以非零退出。基础单元测试不需要外部库；标定集成测试另需视觉库和机器人应用库，缺失时的跳过不代表通过。

ROS 2 Humble 状态接入（先按依赖仓库说明单独启动控制器仿真）：

```bash
bash scripts/build_ros.sh
source scripts/env.sh
ros2 launch mmc_coin_battery_station station.launch.py
# 第二个终端也 source scripts/env.sh
ros2 topic echo /mmc_coin_battery/status
ros2 service call /mmc_coin_battery/self_check std_srvs/srv/Trigger '{}'
```

默认 ROS 配置订阅 `/mmc_coin_battery/robots/arm_nero/state` 和
`/piper/state`，不启动底层控制器。缺少配置机器人、反馈失效或控制器报错都会使自检失败；当前自检不判定使能、夹具、标定或生产就绪。

ROS domain 由本站统一设置，同款机械臂以独立 namespace 区分。控制服务默认 headless，
Dashboard 独立运行；界面退出不关闭控制器。配置、启动命令及验证范围见
[运行身份与界面分离](docs/runtime_identity.md)。

| 目录 | 职责 |
| --- | --- |
| `ros2/mmc_coin_battery_station/` | 本站任务目录、CLI、ROS 入口与可安装配置 |
| `templates/station_reference/` | 可抽取的通用运行参考包，本站直接依赖这一份实现 |
| `config/dependencies.json` | 仓库内子模块路径、上游分支及版本观察记录 |
| `recipes/`、`plans/` | 本站工艺需求和实验计划；不含猜测的运动目标 |
| `tests/` | 无 ROS 单元测试及独立 DDS 接入测试 |
| `.vscode/`、`scripts/` | 本地开发、构建、诊断入口 |

AI 自动开发、双相机标记中心触碰和局部数字孪生的实施顺序见
[AI 工位流程](plans/ai_station_workflow.md)，真实验证范围见
[本轮进度](docs/ai_station_progress.md)。当前已实现离线标记候选生成，尚未完成真机中心触碰。

阅读 [架构](docs/architecture.md)、[接口](docs/contracts.md)、[开发与依赖](docs/development.md)、[测试](docs/testing.md)、[实施路线](plans/roadmap.md)、[复用模板](templates/station_reference/README.md)。

初始验证：35 项核心测试、1 项 DDS 测试、ROS 构建和独立 wheel 安装通过，详见 [验证记录](docs/validation.md)。

当前 `cam_calib` 分支正在开发双相机标定与机器人精度验证，使用 `industry_cv` 中的
`camera_calibration_toolkit` 子模块。目标、数据划分和验收要求见
[标定与精度计划](plans/camera_calibration.md)，控制研究见 [公开资料依据](docs/controller_research.md)。

通用视觉能力正在从远端 `main` 重新开发于 `third_party/industry_cv` 的 `dev` 分支，
相邻旧工作树保留为只读参考。新标定、重建与顺序角点接口及真机迁移范围见
[视觉子模块重建计划](plans/vision_rebuild.md)。求解、报告、采图、接触和角点修正软件
已接入新视觉接口；实物 TCP 与完整角点访问仍未验收。

采图必须显式执行，计划保存在本地且包含有限工作范围、当前坐标和位姿；导入不操作硬件：

```bash
bash scripts/calibration_capture.sh --plan LOCAL_PLAN --directory NEW_RUN_DIR --check
# 已检查现场和计划后，明确指定目标 ROS domain：
ROS_DOMAIN_ID=0 bash scripts/calibration_capture.sh --plan LOCAL_PLAN --directory NEW_RUN_DIR --execute
.venv-vision/bin/python -m mmc_coin_battery_station.calibration.solve \
  --captures RUN_DIR --output NEW_RESULT_DIR \
  --toolkit-root third_party/industry_cv/third_party/camera_calibration_toolkit
```

采图主动保持只表示获得实测稳定观测，不等于运动目标精度合格。校准、角点接触、
重复定位和动态跟踪分别验证；搬运开发成果保留在 `move_battery`，本分支尚未合并。

已采集的实际位姿可以生成后续重放计划，不重复手工设计路径：

```bash
.venv/bin/python -m mmc_coin_battery_station.calibration.replay \
  --captures RUN_DIR --start-state FRESH_STATE_JSON --output NEW_LOCAL_PLAN
```

该命令只生成文件；执行前仍检查当前起点、工具坐标、工作范围及板/相机安装状态。
实际进度、精度边界与复测证据见 [标定验证进度](docs/calibration_progress.md)。

新环境通过 `bash scripts/bootstrap_vision.sh` 安装；离线求解和报告不需要机器人库。
普通真机采图另用 `bash scripts/bootstrap_vision.sh --robot`，先由 sensors launch
发布三路硬件 ROS 图像，然后运行
`scripts/vision_capture.sh` 的 `--check`、`--observe COUNT` 或显式 `--execute`。
现场计划使用统一控制器的 ROS namespace（与底层驱动 namespace 分别配置），
每个采样点显式声明 `fit` 或 `validation`。旧采图脚本现在转发至相同入口；
曝光、对焦及解码线程实验尚未接入新相机适配器，会在打开硬件前明确拒绝。

已有标定结果可离线生成工具库原生 HTML 报告，无需 ROS、相机连接或机器人操作：

```bash
bash scripts/calibration_report.sh --solution SAVED_RESULT_DIR --output NEW_REPORT_DIR
```

直接用浏览器打开输出目录的 `intrinsics/calibration_report.html` 或
`handeye/calibration_report.html`。页面由子模块 `generate_calibration_report()`
原样生成，本站不添加表格、提示、样式或自定义总览。此命令恢复
`upstream-intrinsics.json`、`upstream-handeye.json` 并读取其中引用的原图，不重新拟合。
工位验收状态与独立验证结果另存于 `source/result.json`，生成记录在 `manifest.json`。

按工具库 README 从原始采图重新计算，再从同一个标定对象生成报告：

```bash
bash scripts/calibration_report.sh --solution SAVED_RESULT_DIR --output NEW_RESULT_DIR --recompute
```

新结果与旧结果分别保存；直接打开
`NEW_RESULT_DIR/intrinsics/calibration_report.html` 或
`NEW_RESULT_DIR/handeye/calibration_report.html`，无需启动 Web 服务。
重算沿用原有拟合/验证划分。报告内容与呈现方式由子模块维护，本站只调用其接口。

现有手眼结果已由用户检查并验收。新流程的覆盖采图和 TCP 角点接触仍受到电机速度
监测事件影响，具体证据和恢复条件见[当前标定阻塞](docs/calibration_blocker.md)。
已有采图及软件测试不代表 TCP 或机器人执行精度验收。

本地采图计划可选 `motor_velocity_limit_rad_s`（大于 0、至多 0.15 rad/s），
显式请求控制器的逐帧电机速度监测。程序确认监测生效后才运动；中止后保留事件，
核对当前保持指令并恢复本次设置。此软件监测不等于物理速度硬限幅，恢复也不把
失败动作改为成功。未配置该项及只读观察均不修改监测设置。
