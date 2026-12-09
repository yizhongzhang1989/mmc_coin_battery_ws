# 本地开发与依赖

在 VS Code 打开本仓库，基础只读开发选择 `.venv/bin/python`，标定开发选择
`.venv-vision/bin/python`。`scripts/test.sh` 不启动机器人。

## 子模块是唯一运行来源

```bash
git submodule update --init --recursive
python3 scripts/dependencies.py --require-all
bash scripts/bootstrap.sh
bash scripts/bootstrap_vision.sh --robot
bash scripts/bootstrap_controllers.sh
```

依赖只经 `config/dependencies.json` 解析到本站 `third_party/`：

| 子模块 | 本地开发分支 | 跟踪的远端分支 |
| --- | --- | --- |
| `nero_control` | `dev` | `origin/dev` |
| `piper_control` | `dev` | `origin/dev` |
| `robot_application_toolkit` | `dev` | `origin/dev` |
| `industry_cv` | `dev` | `origin/dev` |

`industry_cv` 嵌套的 `camera_calibration_toolkit` 同样使用 `dev` 跟踪 `origin/dev`。
`robot_application_toolkit` 嵌套的第三方依赖 `3dconnexion_ros2` 保持固定提交。
开发修改推送到各仓库的 `dev`，验证后通过 PR 将 `dev` 合并到 `main`；大型修改可先
从 `dev` 创建功能分支，通过 PR 合并到 `dev`。分支名称相同不代表跟踪关系正确，
可用 `git branch -vv` 检查；`dev` 的上游应为 `origin/dev`。

父仓库 gitlink 固定具体提交。普通 `git submodule update --init --recursive` 按
gitlink 检出，可能处于 detached HEAD，不自动跟随远端新提交。`.gitmodules` 中的
`branch = dev` 仅指定显式执行 `git submodule update --remote` 时选取的远端分支。
首次 clone 后如需开发，在目标子模块目录中执行：

```bash
git fetch origin
git switch --track -c dev origin/dev  # 本地尚无 dev 时
# 已有本地 dev 时，改用 git switch dev
```

在 `dev` 提交经过验证的修改后，执行 `git push origin dev`，再创建目标为 `main`
的 PR。父仓库按需记录经过验证的新 gitlink；发布前必须先让依赖提交在远端可获取。

未初始化子模块不会回退相邻仓库。旧 `MMC_*_PATH` 环境变量若指向不同位置会明确
失败；指向同一子模块则允许。符号链接也不能把依赖导出本站目录。
原有工作树只作历史参考，不参与构建、安装、测试或启动。

两个控制器分别安装到各自子模块的 `.venv`；通用应用库安装到这些环境及本站视觉
环境中。`bootstrap_controllers.sh` 只安装 Python 依赖，不启动 ROS、CAN 或机器人。
Piper 默认使用自己携带的 `vendor/Piper_workspace`；工位 launch 显式设置这个路径，
避免继承终端中其它工作树的设置。依赖构建输出和虚拟环境都留在忽略目录。

视觉数值依赖由 `requirements-vision.txt` 固定；通用库不固定现场版本。升级后必须
比较原始图像检测、独立误差和实际依赖版本，不能仅凭可导入就确认标定有效。

本轮上游基线、回退记录和实际验证范围见[子模块迁移记录](submodules.md)。

## ROS 环境与跨机器人验证

目标 Ubuntu 22.04 / ROS 2 Humble。ROS 依赖包括 rclpy、std_msgs、std_srvs、sensor_msgs、
control_msgs、launch、launch_ros、ament_index_python 和 ament_python。
系统依赖通过 ROS 安装流程／rosdep 安装，独立于机器人仓库。当前机器缺少系统
control_msgs，开发验证使用从 ROS 软件源下载并解包到本站 `.runtime/ros_deps` 的包，
工位的 `install/setup.bash` 会加载它；不借用相邻控制器的构建目录。新机器推荐安装系统包
`ros-humble-control-msgs`。

```bash
bash scripts/build_ros.sh
source install/setup.bash
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=sim
```

默认清单同时包含 Nero 和 Piper；通用运行时不根据机器人型号分派工艺逻辑。
控制器模块、命名空间、参数、端口和设备路径由清单声明。可用单设备 launch 分别
检查它们，也可以总启动验证两者。隔离测试还使用同一应用客户端和 ROS 遥操契约
验证两种仿真后端；型号专用诊断能力仍需能力检查，不推断所有扩展接口相同。

本站 `scripts/build_ros.sh` 已包括 Piper 原生驱动、模型和消息包；Nero 硬件 SDK
按子模块 README 安装。构建不是使能或启动。脚本经依赖清单解析公共包、视觉 ROS 包
和 Piper ROS 包目录，再按 `mmc_coin_battery_station` 的依赖闭包构建；不扫描全部
嵌套仓库。子模块仍可独立构建，但不是本站运行所需的额外前置。
分组启动、硬件限制和旧 HTTP 命令迁移范围见[启动说明](startup.md)。

公共参考包仍位于 `templates/station_reference`；未来独立后可迁入子模块，本站
import 与现场任务不应因此变化。
