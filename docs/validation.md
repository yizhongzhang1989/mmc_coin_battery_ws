# 初始框架验证记录

日期：2026-11-27（Asia/Shanghai）。环境：本机 Python 3.10.12、ROS 2 Humble。

| 检查 | 结果 |
| --- | --- |
| `bash scripts/test.sh` | Ruff 检查/格式通过；35 项纯 Python 单元测试通过 |
| 隔离 DDS 测试（domain 87、localhost、MMC_TEST_ROS=1） | 1 项通过；真实消息、服务、状态发布、坏数据与反馈超时 |
| `bash scripts/build_ros.sh` | station_runtime、mmc_coin_battery_station 两个包构建通过 |
| 两个 wheel 构建并安装到独立 venv | 通过；从 `/tmp` 调用 CLI 自检、目录、计划，均输出合法 JSON |
| 独立安装后的 `run board_to_board` | 返回 NOT_IMPLEMENTED，退出码 2 |
| 安装后的 ROS launch（domain 88、独立测试 namespace） | 启动及服务调用通过；缺反馈返回 NO_FEEDBACK / success=false；测试进程已退出 |
| `scripts/dependencies.py --require-all` | 四个相邻依赖均可发现，未修改它们 |
| Shell 语法与 Git diff 空白检查 | 通过 |

依赖版本清单保留开发开始时的观察值。开发期间 Piper HEAD 由 `14f29f8…` 更新为 `e0dea95…`，依赖检查正确报告 `matches_observed_commit=false`；本站没有执行依赖更新。这说明该清单是观察与发现机制，不是本地并行开发工作树的版本锁。

GitHub CI 配置已添加，但未推送或在远端运行。没有运行真实 Nero/Piper 控制器仿真、相机、机器人硬件运动、板到板或 PCB 装配；这些仍按里程碑计划实施。测试成功不代表生产就绪。

## 2026-12-04 提交前复核

- `bash scripts/test.sh`：Ruff 检查和格式检查通过，160 项单元测试通过。
- `.venv-vision` 中禁用 pytest 插件自动加载运行 `tests/vision`：16 项通过。
- 按测试文档运行 `tests/ros`：6 项通过；使用经检查空闲的 domain 87、
  `ROS_LOCALHOST_ONLY=1`、Cyclone DDS 和本地假发布者／控制器。
- `bash scripts/build_ros.sh`：两个本站 ROS 包构建通过。
- 使用 `uv build --wheel` 构建两个包，并在仓库外新建的干净 uv venv 中安装：
  导入、mock 自检、两个计划查询、全部 7 个 launch 文件、设备清单和 dashboard
  页面检查通过。`board_to_board` 与 `battery_install` 均保持 `planned`，执行返回
  `NOT_IMPLEMENTED` 和退出码 2。初次使用 Python build/venv 的尝试因本机缺少
  wheel、pip/ensurepip 未完成；最终通过仓库引导脚本支持的 uv 完成构建和安装验证。
- 依赖检查通过，四个子模块 HEAD 均与配置中的版本一致。`industry_cv` 内已有的
  嵌套工具库指针暂存变更保留在其工作树，未纳入本站提交；该指针差异仅涉及上游
  CI 和贡献说明，测试使用了当前工作树。

本轮未重新运行外部依赖完整测试、真实控制器仿真、浏览器或硬件实验，也未运行远端
CI。上述结果仅验证软件、隔离 ROS 消息路径和安装，不构成标定、运动或生产验收。

## 2026-12-04 嵌套依赖提交复核

随后按用户要求，在 `industry_cv` 提交原有的嵌套工具库指针变更，本站同步 gitlink
与 `config/dependencies.json` 中的版本记录。工具库由 `63fd085` 更新至 `5861d45`，
差异仅包含 CI 和贡献说明；算法、ROS 接入和打包代码未变。

`industry_cv` 的 106 项测试、Ruff 检查和格式检查通过；本站再次运行
`bash scripts/test.sh`，160 项单元测试及静态检查通过。依赖检查确认所有子模块
版本与配置一致、工作树干净。本次未重复 DDS、打包和硬件验证。
