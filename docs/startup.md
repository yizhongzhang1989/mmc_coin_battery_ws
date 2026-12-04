# ROS 工位启动与流程检查

工位入口是 `ros2 launch mmc_coin_battery_station bringup.launch.py`。默认 `mode:=sim`，
相机显示明确标识的合成图，机器人使用各自仓库的仿真后端；不连接真机，不自动使能。
现场设备清单在 `config/workstation.json`（随仓库提交），公共编排、
ROS 相机适配、就绪检查和 dashboard 位于 `templates/station_reference`。

## 顺序与独立入口

| 顺序 | 启动文件 | 实际就绪依据 |
| --- | --- | --- |
| 1 | `dashboard.launch.py` | 本地 HTTP 已绑定并运行，ROS dashboard 心跳新鲜；同时启动本站只读任务／状态节点 |
| 2 | `sensors.launch.py` | 清单内每一路相机已发布新鲜 ROS 图像，模式与本次启动一致 |
| 3 | `robots.launch.py` | 每台控制器通过 ROS 发布合法、新鲜、connected 且无 errors 的状态；不要求 enabled |
| 总入口 | `bringup.launch.py` | 前一阶段的就绪进程成功退出后才启动后一阶段；没有固定延时放行 |

手动启动时，在三个终端分别 source 同一环境、选择相同 ROS domain 和 mode，按以上
顺序执行。各组 launch 可以独立调试；总入口负责完整顺序约束。单设备入口为
`camera.launch.py id:=wrist` 与 `robot.launch.py id:=arm_piper`，也可选择清单内其它 ID。
原 `station.launch.py` 保留为只读观察入口，不是总启动入口。

```bash
git submodule update --init --recursive
bash scripts/bootstrap_vision.sh --robot
bash scripts/bootstrap_controllers.sh
bash scripts/build_ros.sh
source scripts/env.sh
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=sim
```

默认 dashboard 为 `http://127.0.0.1:8098`。端口、设备数组和共享参数统一修改根目录的 `config/workstation.json`。
`source scripts/env.sh` 设置 `MMC_STATION_CONFIG` 指向该文件；临时实验仍可显式传入
`config:=EXPLICIT_CONFIG`。ROS 包内同名文件为相对符号链接，安装后包含同一配置内容。两个控制器使用各自子模块内的 venv；ROS `control_msgs` 须安装到系统或本站开发 overlay。
路径统一经 `config/dependencies.json` 解析，缺失子模块不会回退外部工作树。总启动不会
安装软件、改变 CAN 配置或修改相邻仓库。

```bash
# 三个终端，均先 source scripts/env.sh
ros2 launch mmc_coin_battery_station dashboard.launch.py mode:=sim
ros2 launch mmc_coin_battery_station sensors.launch.py mode:=sim
ros2 launch mmc_coin_battery_station robots.launch.py mode:=sim
```

`scripts/env.sh` 设置 `MMC_STATION_ROOT`、`MMC_DEPENDENCIES_FILE` 和
`MMC_STATION_PYTHON`；后者优先使用本站视觉 venv。Nero/Piper 子进程使用各自 venv 和
`scripts/env.sh`，保持显式 ROS domain，默认统一使用 Cyclone DDS；覆盖中间件时必须保持所有进程一致。仓库外安装可用 launch 的 `workspace`、
`dependencies`、`python` 参数传入对应位置，不依赖当前工作目录或已提交的用户路径。

## 硬件模式与已有服务

硬件模式显式指定 `mode:=hardware`。腕部、固定相机分别读取原有的
`config/local/wrist_camera.env` 和 `config/local/camera.env`，凭据只进入相机进程环境，
不通过 ROS 参数、launch argv 或 dashboard 传递。外部 USB 相机需要在
`config/local/bringup.env` 设置 `MMC_OVERVIEW_DEVICE`，使用经过确认的稳定设备路径；
Nero 需要 `MMC_NERO_CAN`。环境文件只解析 `KEY=value`，不执行 shell，已有环境变量优先。

确认设备配置后，在同一 domain 内按相同三阶段顺序启动：

```bash
source scripts/env.sh
# ROS_DOMAIN_ID 选择该工位实际使用的 domain；现有 Piper 驱动需与之相同。
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=hardware
```

Piper 的 `--launch-driver` 会自动使能电机，本站不传入这一选项。当前硬件入口启动
统一控制服务并附着已运行的底层驱动；**尚不提供 Piper 底层驱动的无使能冷启动**。
该能力需要由第三层提供合适的生命周期接口，不能把会自动使能的 vendor launch
直接包装成本站无动作启动。Nero 启动服务与显式使能保持分离。

已运行服务不会被自动杀掉、替换或接管。端口占用、同一 ROS namespace 已有发布者、
同一组件已有启动进程都会拒绝重复启动；硬件相机另有独占进程锁。旧分支启动的
dashboard 或采图程序不归新 launch 所有，应在现场安排切换后再启用新的硬件流程。
本次验证没有重启当前真机服务。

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

## 全流程审计中仍需迁移的内容

| 项目 | 本次状态 |
| --- | --- |
| ROS 总启动、分组和单设备 launch | 已实现，依照实际就绪顺序推进 |
| 相机统一所有权与 ROS 图像供给 | 已实现；新标定入口已迁移订阅 |
| 工位 dashboard 的数据、自检和停止控制 | 已通过 ROS 接入 |
| 旧标定实验的具体运动、租约、参数及坐标事务 | **仍依赖 robot_application_toolkit 的 HTTP 命令接口**；其 RosRobotClient 名称不代表命令也走 ROS |
| Piper 底层驱动无使能冷启动 | 第三层尚无已验收入口；本站不自动调用会使能的启动选项 |
| 全点接触、TCP 及电池任务验收 | 不属于启动就绪；原失败与 planned 状态保留 |

当前外部 ROS 桥有状态、轨迹、servo、enable/stop 等接口，但未提供本站实验所需的
完整租约 token、参数版本及坐标事务协议。直接把现有 HTTP 调用替换成无租约 ROS
调用会破坏控制权语义。因此本次没有把这部分宣称为“全项目控制已完全 ROS 化”，
也没有修改相邻仓库绕过接口差异；后续需先在机器人应用库和第三层补齐这一契约。

## 失败、退出与验证边界

就绪超时或关键进程异常退出会使总 launch 失败并清理本次启动的进程，不启动后续
阶段，也不自动重试。Ctrl+C 通过 ROS launch 向本次拥有的进程发送退出信号；
机器人控制服务的保持／退出由第三层执行，不等于失能或硬件急停。
运行期间设备数据变旧时，dashboard 会显示失效；工艺执行仍须执行自己的实时互锁。

已在隔离 DDS 域验证三阶段顺序、相机消息时效和模式、ROS 停止调用、超时拒绝、
传感器启动失败时不启动机器人，以及异常退出清理。另用两个依赖仓库的真实仿真
后端和三路合成相机完成总启动及浏览器检查，机器人保持失能。测试记录留在本地
运行目录；这些验证不等于硬件冷启动、真机运动或标定精度验收。
