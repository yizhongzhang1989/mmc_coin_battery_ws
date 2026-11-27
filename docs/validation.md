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
