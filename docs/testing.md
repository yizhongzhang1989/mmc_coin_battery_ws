# 独立验证体系

用户所说的工位“单元测试”包含离线运动实验和系统验证。这里将其与纯软件单元测试区分：板到板搬运属于独立工位场景测试，需要分阶段接入 mock、仿真和现场硬件，但始终不要求厂级系统在线。

| 层级 | 依赖 | 首版状态 | 验证内容 |
| --- | --- | --- | --- |
| 核心单元测试 | Python，无 ROS/外部 repo | 已实现 | 配置拒绝、多机器人反馈、超时、异常与任务拒绝 |
| ROS 契约/传输 | ROS DDS + 本地假发布者 | 已实现 | 真消息订阅、自检服务、状态发布、失联与坏数据 |
| 控制器仿真集成 | Nero/Piper sim | 计划 | 能力发现、轨迹接受/结果/取消、异常停止 |
| 感知回放 | industry_cv + 已知图像/标定夹具 | 计划 | 检测稳定、坐标一致性、空板/遮挡/无效标定 |
| 独立硬件运动 | 机器人、夹具、工具、传感器 | 计划 | 先空载，再单电池板到板，再连续搬运 |
| 完整本站系统 | 上述设备 + 厂级假客户端 | 计划 | 任务生命周期、断线、恢复、生产入口一致性 |

核心测试及静态检查：

```bash
bash scripts/bootstrap.sh
bash scripts/test.sh
```

隔离 ROS 测试，命名空间随机，仅创建假发布者，不调用现有机器人服务：

```bash
source /opt/ros/humble/setup.bash
ROS_DOMAIN_ID=87 ROS_LOCALHOST_ONLY=1 MMC_TEST_ROS=1 PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 \
  .venv/bin/python -m pytest tests/ros -q
```

普通 pytest 不自动运行 DDS 测试；显式开启后 ROS 不可用即失败，不能以跳过伪装成功。domain 87 仅为本地测试示例；若已有程序使用它，选择空闲 domain。

安装验证应将两个 wheel 安装到干净 venv，在仓库外执行 `station-cli self-check` 与 `station-cli plan board_to_board`。CI 已配置该检查；ROS 检查目前需本地 ROS 环境，未在 GitHub CI 自动安装 ROS。

所有 mock/假发布者结果仅证明软件和消息路径。没有真实控制器仿真、相机、机器人运动或 PCB 装配验收记录。现场通过条件和失败注入矩阵见 [板到板实验计划](../plans/board_to_board.md)。
