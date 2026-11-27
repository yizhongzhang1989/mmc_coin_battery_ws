# 本地开发与依赖

运行 README 中 bootstrap 后，在 VS Code 打开本目录，选择 `.venv/bin/python`，即可使用“工位：离线自检”调试配置及 test/build/dependencies 任务。`scripts/test.sh` 不启动 ROS 或机器人。

## 外部依赖保持原位

`python3 scripts/dependencies.py --require-all` 仅读取四个仓库路径、HEAD、dirty 状态。解析顺序为每个依赖专用环境变量 → 已初始化的 `third_party/<name>` → 相邻 `../<name>`。显式环境变量即使指向不存在的目录也不会静默回退。仅报告可用性，不会安装、检出、启动进程或修改依赖。

当前 ROS 观察节点直接使用现有控制器的消息契约，不导入其 Python 包。应用工具库和视觉库预留为按能力接入的依赖，首版核心不强制安装它们。需要开发该适配层时可在开发 venv 中 editable 安装：

```bash
uv pip install --python .venv/bin/python -e ../robot_application_toolkit/ros2/robot_application_toolkit -e ../industry_cv
```

控制器推荐继续使用各自的 venv 和启动脚本，避免把机器人驱动、仿真依赖装入工位核心。它们通过 ROS 进程边界协作；使用相同 `ROS_DOMAIN_ID` 和兼容 RMW。不要把包含嵌套 vendor 的四个仓库整体交给 colcon 自动递归发现，本站构建脚本只列出两个明确包路径。

## ROS 环境

目标 Ubuntu 22.04 / ROS 2 Humble。ROS 依赖为 rclpy、std_msgs、std_srvs、launch_ros、ament_index_python、ament_python；系统未安装时按 ROS 官方安装流程及 rosdep 补齐。核心测试只要求 Python 3.10+。

`bash scripts/build_ros.sh` 构建两个包，`source scripts/env.sh` 加载 ROS 和本站 overlay；默认 domain 42，可事先覆盖。ROS 模式默认只观察，不创建仿真器。按 Nero/Piper 的 README 手动启动 `--backend sim --ros`，分别选择 `/nero`、`/robot`，并确认两边 domain 相同。

只观察单台机器人时，复制 `ros2/mmc_coin_battery_station/config/ros_observe.json` 到 `config/local/`，删除不参与的机器人项，再运行：

```bash
ros2 launch mmc_coin_battery_station station.launch.py config:=/absolute/path/to/local.json
```

## 未来转为子模块

这是迁移说明，本次没有执行。待依赖需要的变更正式提交后，在本站执行对应 `git submodule add <manifest.url> <manifest.submodule_path>`，再在子模块中检出验收过的提交，提交 `.gitmodules` 与 gitlink。例如：

```bash
git submodule add https://github.com/yizhongzhang1989/industry_cv.git third_party/industry_cv
# 检出实际已验收的 commit 后，再提交子模块指针。
git submodule update --init --recursive
```

清单记录的是开发开始时的 HEAD 观察值，Nero/Piper 当时有未提交内容，因此不是依赖锁定或全部验收承诺。切换前记录必要工作树变更并完成接口/现场回归；不能仅固定 HEAD 就声称复现了当前工作树。原相邻目录仍保留，迁移后脚本会优先识别子模块。以后 clone 使用 `--recurse-submodules`。

公共 station_runtime 抽取为独立 repo 后按同样方式迁移至 `third_party/station_runtime`，调整构建、安装及测试的路径；本站 import 和现场任务无需变化。当前参考包尚未独立发布。
