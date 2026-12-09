# ROS 工位启动与流程检查

工位入口是 `ros2 launch mmc_coin_battery_station bringup.launch.py`。默认 `mode:=sim`，
相机显示明确标识的合成图，机器人使用各自仓库的仿真后端；不连接真机，不自动使能。
现场设备清单在 `config/workstation.json`（随仓库提交），公共编排、
就绪检查和 dashboard 位于 `templates/station_reference`；相机直接使用
`industry_cv_ros` 的 `camera_node_rtsp` / `camera_node_usb`。
默认清单启用 `robot_status_redis`，需要预先运行本机 Redis 服务器。
配置入口与状态/参数保存见[统一节点配置](node_configuration.md)。

## 标准工作空间环境

第一次接入 USB-CAN 的电脑，先按 [Piper USB-CAN 首次配置](../third_party/piper_control/docs/usb-can-setup.md)
检查系统驱动、确认接口身份并启用 1 Mbps。固定命名和开机启用由工位部署管理；
`source` 与普通机器人 launch 不代替这些系统配置。

首次构建运行 `bash scripts/build_ros.sh`；之后每个终端只需 `source install/setup.bash`。
同一次 colcon 构建包含工位包、公共运行包、Piper 原生驱动、描述和接口，不依赖
其它工作树或 `/tmp` 实验安装。`mmc_coin_battery_environment` 是本站的环境包，
通过标准 ament hook 加载工位 domain、依赖路径、Python 环境和 Piper 配置目录；
子模块仍不选择 domain。source 仅加载环境，不打开 CAN、启动节点或使能电机。

SpaceMouse 的 `spacenav` 驱动和 `spacemouse` 网页包也包含在统一构建中，源码来自
依赖清单解析的 `robot_application_toolkit/third_party/3dconnexion_ros2`，无需额外
source 子模块工作空间。更新旧安装后执行：

```bash
bash scripts/build_ros.sh
source install/setup.bash
ros2 launch spacemouse spacemouse.launch.py dashboard_port:=8080
```

网页地址为 `http://127.0.0.1:8080`；该入口只启动输入驱动、位姿积分和输入可视化，
不启动机器人控制器。省略 `dashboard_port` 不启动网页。系统依赖 `libspnav-dev`
和正在运行的 `spacenavd`，部署方法见
[SpaceMouse 系统安装](../third_party/robot_application_toolkit/docs/spacemouse-system-install.md)。
与 Piper 配合时，两终端的 `ROS_DOMAIN_ID` 和 `ROS_LOCALHOST_ONLY` 必须一致；
实时控制的开始、回中与停止规则见
[Piper Dashboard](../third_party/piper_control/docs/dashboard.md)。

Piper 模块自身提供可复用入口，已包含在本站构建中；在其他工位也使用相同命令：

```bash
source install/setup.bash
# 一个终端启动原生驱动、控制服务及可选网页
ros2 launch piper_control control.launch.py backend:=hardware dashboard_port:=8090
```

`control.launch.py` 默认 `backend:=sim`，仿真初始失能。显式选择 hardware 时，
默认复用已有驱动，没有时启动原生驱动并使能保持；反馈就绪后开放控制接口。
仅附着已有驱动使用 `start_driver:=false`。省略 `dashboard_port` 不启动网页。
配置用 `config:=FILE` 指定一次，默认是 Piper 根目录的 config/piper.yaml。
控制服务退出保留原生保持，再次启动会复用；没有自动恢复故障或运动。
`dashboard.launch.py dashboard_port:=8090`
可单独连接已有服务。模块不读取本站清单、不设置 domain；多个实例通过 namespace
和端口区分。独立构建、配置与多臂说明见 [Piper README](../third_party/piper_control/README.md)。
本站 `robot.launch.py` 另按设备清单选择实例、配置及 profile，并添加设备发现与进程
预检；两种入口运行同一 `piper_control` 控制器，不应同时启动同一硬件臂的控制服务。

`driver.launch.py startup_mode:=observe` 仅发布真实反馈，不发送 CAN 指令，适合诊断。
驱动失败会让 launch 返回非零。遇到 `CAN receive stream did not become ready` 时，
还需区分通信故障与固件没有周期反馈；Leader 拖动残留可能造成后者。当前不会在
未知物理按钮状态下强行恢复 Follower，完整的退出／重启控制周期尚未验收。

单独启动 Piper 底层驱动：

```bash
source install/setup.bash
ros2 launch piper_x_driver all_arms.launch.py
```

此依赖的**常规 launch 会使能配置中的机械臂**，不自动归零，不启动 Dashboard。
默认配置来自依赖清单解析出的 Piper `config/piper.yaml`。公共入口使用
`ros2 launch piper_control driver.launch.py config:=FILE`；上层 control launch
也传入同一 `config:=FILE`。底层兼容入口接受 `config_file:=FILE`。它不是受控恢复事务，环境安装验证不证明
前次真机恢复故障已解决。已有驱动应先按其退出语义结束，重复启动仍受 CAN 所有权约束。

只启动工位的 headless Piper 控制服务：

```bash
source install/setup.bash
ros2 launch mmc_coin_battery_station robot.launch.py mode:=hardware id:=arm_piper
```

此入口只附着已经正常运行的底层驱动，不自动使能；控制 namespace 为
`/piper`，与原生驱动共用同一 namespace，分别使用各自的节点与 topic 名称。
两个终端的 `ROS_DOMAIN_ID` 与 `ROS_LOCALHOST_ONLY` 必须一致；继承的隔离测试设置
可能使同一 domain 的进程互不可见，source setup 不会清除调用方的显式设置。
`scripts/env.sh` 保留兼容用途，完成构建后转发到标准 setup。

需要同时启动该机械臂的独立 Dashboard，给 `robot.launch.py` 指定 `dashboard_port`：

```bash
source install/setup.bash
ros2 launch mmc_coin_battery_station robot.launch.py mode:=hardware id:=arm_piper dashboard_port:=8090
```

此时 Piper 网页为 `http://127.0.0.1:8090`，后台直接使用 `/piper/control` ROS 服务。不指定 `dashboard_port`
就只启动控制服务；Nero 同样支持该参数，可选 `dashboard_port:=8091`，控制服务为 8093。
`robots.launch.py` 使用该参数时须以 `id` 选择一台机械臂；多台网页分别启动并指定不同端口。
客户端模块在 `robots[].dashboard` 配置，网页端口只由 launch 参数指定。
这里启动的网页是机械臂调试界面；工位标定台仍由 `dashboard.launch.py` 提供，端口 8098。

控制服务已经运行时，只补开或重启网页可执行：

```bash
ros2 launch mmc_coin_battery_station robot_dashboard.launch.py mode:=hardware id:=arm_piper dashboard_port:=8090
```

单独的网页 launch 未指定端口时也不启动任何进程。网页进程退出、启动失败或端口被占用
不关闭控制器；该入口不启动控制器，也不连接 CAN。结束整个 `robot.launch.py`
会结束它拥有的控制服务，仍遵循控制器原有
保持与退出语义。此组合入口不替代底层驱动启动或未完成的硬件恢复。

## 顺序与独立入口

| 顺序 | 启动文件 | 实际就绪依据 |
| --- | --- | --- |
| 0 | `status.launch.py` | Redis 连接与恢复完成，状态服务健康消息新鲜；清单可显式禁用此服务 |
| 并行客户端 | `dashboard.launch.py` | 本地 HTTP 与 ROS 心跳单独报告；同时启动本站只读任务／状态节点；界面故障不关闭控制器 |
| 1 | `sensors.launch.py` | 清单内每一路相机已发布新鲜 ROS 图像，模式与本次启动一致 |
| 2 | `robots.launch.py` | 每台控制器通过 ROS 发布合法、新鲜、connected 且无 errors 的状态；不要求 enabled |
| 总入口 | `bringup.launch.py` | 前一阶段的就绪进程成功退出后才启动后一阶段；没有固定延时放行 |

手动启动时，在各终端分别 source 同一环境、选择相同 ROS domain 和 mode，按以上
顺序执行基础设施、传感器和控制器，Dashboard 可独立启动和退出。各组 launch 可以独立调试；总入口负责核心设备顺序约束。单设备入口为
`camera.launch.py id:=wrist` 与 `robot.launch.py id:=arm_piper`，也可选择清单内其它 ID。
原 `station.launch.py` 保留为只读观察入口，不是总启动入口。

```bash
git submodule update --init --recursive
bash scripts/bootstrap_vision.sh --robot
bash scripts/bootstrap_controllers.sh
bash scripts/build_ros.sh
source install/setup.bash
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=sim
```

默认 dashboard 为 `http://127.0.0.1:8098`。端口、设备数组和共享参数统一修改根目录的 `config/workstation.json`。
`source install/setup.bash` 设置 `MMC_STATION_CONFIG` 指向该文件；临时实验仍可显式传入
`config:=EXPLICIT_CONFIG`。ROS 包内同名文件为相对符号链接，安装后包含同一配置内容。两个控制器使用各自子模块内的 venv；ROS `control_msgs` 须安装到系统或本站开发 overlay。
路径统一经 `config/dependencies.json` 解析，缺失子模块不会回退外部工作树。总启动不会
安装软件、改变 CAN 配置或修改相邻仓库。

```bash
# 四个终端，均先 source install/setup.bash；Redis 服务器须已运行
ros2 launch mmc_coin_battery_station status.launch.py mode:=sim
ros2 launch mmc_coin_battery_station dashboard.launch.py mode:=sim
ros2 launch mmc_coin_battery_station sensors.launch.py mode:=sim
ros2 launch mmc_coin_battery_station robots.launch.py mode:=sim
```

工位安装环境设置 `MMC_STATION_ROOT`、`MMC_DEPENDENCIES_FILE` 和
`MMC_STATION_PYTHON`；后者优先使用本站视觉 venv。Nero/Piper 子进程使用各自 venv 和
`scripts/env.sh`，保持显式 ROS domain，默认统一使用 Cyclone DDS，并采用包内 0–99 自动参与者编号配置以容纳多节点；
已有 `CYCLONEDDS_URI` 优先。覆盖中间件时必须保持所有进程一致。仓库外安装可用 launch 的 `workspace`、
`dependencies`、`python` 参数传入对应位置，不依赖当前工作目录或已提交的用户路径。

默认 Cyclone DDS 配置申请最多 16 MB 接收缓冲，受主机 `net.core.rmem_max` 限制；
较小上限不阻止节点启动，但可能导致全分辨率原图丢帧。本机三相机实测将上限调整为
33554432 后通过短时连续收图检查。现场管理员可将该数值保存到 `/etc/sysctl.d/`
下的独立配置中；启动脚本不会自行修改内核参数。`scripts/env.sh` 为未显式配置的
OpenBLAS、OpenMP、MKL 使用单线程，避免小矩阵实时反馈计算产生过量线程。

Piper 的单独只读诊断可使用已构建原生驱动的 `startup_mode=observe`，再运行依赖
`piper_control.ros_observation` 转换统一状态；该入口不创建命令通道。它不提供底层
控制接管，不能代替正常控制驱动的冷启动或现场故障恢复，详见[实测记录](calibration_console.md)。

## 硬件模式与已有服务

硬件模式显式指定 `mode:=hardware`。腕部、固定相机分别读取原有的
`config/local/wrist_camera.env` 和 `config/local/camera.env`，凭据只进入相机进程环境，
不通过 ROS 参数、launch argv 或 dashboard 传递。外部 USB 相机需要在
`config/local/bringup.env` 设置 `MMC_OVERVIEW_DEVICE`，使用经过确认的稳定设备路径；
Nero 需要 `MMC_NERO_CAN`。环境文件只解析 `KEY=value`，不执行 shell，已有环境变量优先。

确认设备配置后，在同一 domain 内按上述顺序启动：

```bash
source scripts/env.sh
# ROS_DOMAIN_ID 选择该工位实际使用的 domain；现有 Piper 驱动需与之相同。
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=hardware
```

Piper 的 `--launch-driver` 会自动使能电机，本站不传入这一选项。当前硬件入口启动
统一控制服务并附着已运行的底层驱动；**尚不提供 Piper 正式控制驱动的无使能冷启动**。
该能力需要由第三层提供合适的生命周期接口，不能把会自动使能的 vendor launch
直接包装成本站无动作启动。Nero 启动服务与显式使能保持分离。

已运行服务不会被自动杀掉、替换或接管。端口占用、同一 ROS namespace 已有发布者、
同一组件已有启动进程都会拒绝重复启动；硬件相机另有独占进程锁。旧分支启动的
dashboard 或采图程序不归新 launch 所有，应在现场安排切换后再启用新的硬件流程。
端口预检采用与服务相同的 `SO_REUSEADDR` 语义，允许正常退出后仍有 TCP `TIME_WAIT`
连接的端口重新启动；实际监听中的端口仍拒绝，不能借此接管其它服务。
显式部署与主机重启后的恢复结果见[真机接入检查](calibration_console.md)。

## 数据与控制路径

相机节点发布以下接口，`ID` 来自设备清单：

- `/<station>/cameras/<ID>/image_raw`：`sensor_msgs/Image`，原分辨率 `bgr8`，sensor-data QoS。
- `/<station>/cameras/<ID>/image_raw/compressed`：`sensor_msgs/CompressedImage`，用于预览。
- `/<station>/components/<ID>/health`：JSON `std_msgs/String`，含模式、帧序号和图像接收时间。
- `/<station>/bringup/status`：当前启动阶段和各组件就绪依据。

图像 header 是相机主机接收时间，不是曝光时间；不得据此宣称多相机硬同步。
硬件模式复用 `industry_cv` 采集器；本层只作 ROS 适配，不复制视觉算法。
相机节点拥有设备连接，标定采集订阅三个 ROS 图像主题；只读运动观察也订阅腕部
ROS 图像，两者不再自行打开 RTSP/USB。
`camera_topics`、`camera_health_topics` 可在本地采图计划覆盖；默认模式为 hardware，
仿真图像不能用于显式真机执行。采图参数、曝光和对焦设置应由传感器配置管理，
旧计划中的 `overview_capture` 设置会在采图前明确拒绝。

Dashboard 通过 ROS 读取状态和图像，工位自检调用 `/<station>/self_check`，保持按钮
调用各机器人的 ROS `stop` 服务；不直接向控制器 HTTP API 下命令。停止响应超时
显示结果未知，不自动重试。启动就绪不是工具标定、运动精度或工艺验收。

## 全流程接口与剩余限制

| 项目 | 本次状态 |
| --- | --- |
| ROS 总启动、分组和单设备 launch | 已实现，依照实际就绪顺序推进 |
| 相机统一所有权与 ROS 图像供给 | 已实现；新标定入口已迁移订阅 |
| 工位 dashboard 的数据、自检和停止控制 | 已通过 ROS 接入 |
| 标定实验的具体运动、租约、参数、坐标及恢复事务 | 已通过原生 ROS `N/control` 传输；无 HTTP 回退，见 [控制契约](ros_control.md) |
| Piper 底层驱动无使能冷启动 | 原生 observe 只读观察已实测；正式控制接管尚未验收，本站不自动调用会使能的启动选项 |
| 全点接触、TCP 及电池任务验收 | 不属于启动就绪；原失败与 planned 状态保留 |

Nero/Piper 的原生 ROS 桥在标准状态、轨迹、servo、enable/stop 接口之外，提供带租约
令牌、实例身份、请求身份和截止时间的 `control` 服务。构建会从依赖清单解析并编译
`robot_application_interfaces`。Piper 可通过 `--ros-namespace` 配置统一接口 namespace，
与其底层驱动 namespace 分开；新增同型号机器人不需要修改消费者代码。

旧进程不会自动加载新接口，重新部署必须使用当前子模块和已构建 overlay。
控制器依赖自身的 HTTP API 保留供其它工具使用，本站不再通过它
发出标定或恢复命令。生产动作与硬件验收仍需各自的实施条件。

## 失败、退出与验证边界

基础设施、传感器或控制器就绪超时，以及关键进程异常退出，会使总 launch 失败并清理
本次启动的进程，不启动后续阶段，也不自动重试。Dashboard 是独立客户端，不参加
核心设备就绪门槛，其启动失败或退出不关闭控制器。Ctrl+C 通过 ROS launch 向本次拥有的进程发送退出信号；
机器人控制服务的保持／退出由第三层执行，不等于失能或硬件急停。
运行期间设备数据变旧时，dashboard 会显示失效；工艺执行仍须执行自己的实时互锁。

已在隔离 DDS 域验证三阶段顺序、相机消息时效和模式、ROS 停止调用、超时拒绝、
传感器启动失败时不启动机器人，以及异常退出清理。另用两个依赖仓库的真实仿真
后端和三路合成相机完成总启动及浏览器检查，后加第四相机、温度传感器和另一台
Piper 时消费者无需重启。浏览器显示新设备并通过 ROS 确认新增机器人的保持请求，
三台机器人始终未使能，所有本次启动的进程正常退出。完整范围见[测试说明](testing.md)。
测试记录留在本地运行目录；这些验证不等于硬件冷启动、真机运动或标定精度验收。
