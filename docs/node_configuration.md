# 统一节点配置与本地状态

通用相机属于 `industry_cv/ros2/industry_cv_ros`；配置和 Redis 状态服务属于
`robot_application_toolkit/ros2`。工位只负责设备清单、依赖解析、声明与启动编排。
旧 `station_runtime.ros_camera` 入口已经退役，工位 launch 直接启动
`camera_node_rtsp` / `camera_node_usb`，新相机按清单逐步增加。

## 同一个配置入口

`robot_runtime_common.ConfigManager` 读取显式 YAML/JSON 文件；所有本站 Python ROS
节点通过 `config_file`、`config_key`、`config_root` 参数使用它。`ROBOT_CONFIG_FILE`
可指定缺省文件，工位 launch 会传入选定的清单。没有隐式搜索用户目录的配置单例。

节点参数来自 `shared.parameters` 和 `nodes.<完整节点名>`；也兼容原生 ROS YAML
的 `/**/ros__parameters` 与 `/<node>/ros__parameters`。`config_key` 可选定其它点路径。
`${VAR}` 只对选中的节点参数展开，缺失即报错；未选机器人命令参数保留到加载它的
env 文件后再展开。`paths` 下的相对路径基于配置文件，或显式 `config_root`。

```yaml
shared:
  parameters:
    redis_host: 127.0.0.1
    redis_port: 6379
nodes:
  /mmc_coin_battery/camera_wrist:
    jpeg_quality: 80
    server_port: 8010
  /mmc_coin_battery/dashboard:
    server_port: 8095
  /nero/robot_interface:
    publish_hz: 100.0
  /spacenav:
    full_scale: 350.0
```

覆盖顺序：库默认值 → 工位传入的 `config_defaults` → 允许恢复的已保存参数 →
shared/节点文件参数 → 显式 ROS 参数覆盖。`config_defaults` 是一段 JSON 参数映射，
供 launch 把清单默认帧率传给通用节点，不会压过保存的在线设置。相机的清单身份、
mode、frame/topic 必须与工位声明一致；不能用参数把 sim 清单改为硬件源。
`dashboard` 和 `status_store` 是基础设施保留 ID，不能分配给新增设备。

```bash
ros2 param list /mmc_coin_battery/camera_wrist
ros2 param get /mmc_coin_battery/camera_wrist config_file
ros2 param set /mmc_coin_battery/camera_wrist publish_hz 8.0
ros2 param dump /mmc_coin_battery/camera_wrist --output-dir /tmp/accepted-params
```

类型、范围和有限数值在启动/设置时检查。只有明确声明 mutable 的参数能在线修改；
其余参数要求重启。只有声明 persist 的 mutable 参数自动保存，失败或被其它回调拒绝
的事务不会保存。配置文件不自动热重载；显式文件值优先于恢复值。敏感凭据采用环境
变量，ROS 参数中仅出现变量名。控制令牌、动作请求、使能和设备身份不自动保存/恢复。

## 节点清单与边界

下表涵盖本站的 ROS 入口、内部消费者，以及当前接入的依赖节点；测试节点和未使用
的上游示例不属于部署清单。表中设置均走同一参数声明/文件选择方法。

| 节点/入口 | 主要设置 | 可在线修改/保存 |
| --- | --- | --- |
| `camera_<id>`：RTSP/USB | 源环境变量、格式、frame/topic、时限、预览地址 | `publish_hz`、`publish_ros_image`、`stream_fps`、`jpeg_quality`、`max_width` 可修改并保存 |
| `dashboard` | server_host/port、freshness_s、workspace、dependencies | 只读，重启应用 |
| `station`：两个观察入口 | publish_hz；清单身份与反馈超时绑定现有 runtime | 只读，重启应用 |
| `device_adapter_<id>` | device_id、discovery_ttl_s | 只读，重启声明器 |
| `legacy_feedback_<id>` | publish_state、publish_hz、discovery_ttl_s | 模式与身份绑定 CLI；只读 |
| `wait_for_<stage>` | stage、startup_timeout_s、freshness_s | 只读，单次启动就绪检查 |
| `controller_startup_preflight` | robot_namespace、discovery_wait_s | 只读，不创建命令生产者 |
| `station_image_consumer_<实例>` | 选定 image/health/mode、health_timeout_s | 绑定调用方选定源；只读 |
| `station_robot_feedback_<实例>` | 选定 namespace/state/control/read_only、timeout_s | 绑定设备声明，不保存控制令牌；只读 |
| `/<robot>/robot_interface`：Nero/Piper | publish_hz、robot_namespace | 只读；运动/使能仍走原控制事务 |
| `/robot/piper_feedback_observer` | arm/workspace/namespace、publish_hz、information_output | 只读，不启动控制循环或 CAN 命令 |
| `spacemouse_teleop` | 输入/输出、frame、频率、轴映射、速度、deadman | 全部只读，避免参数变更绕过原门控 |
| `status_store` / `robot_status_node` | Redis 连接、前缀、快照、TTL、Web | 全部只读；密码仅指定 env 名 |
| 原生 `/spacenav`、`/arm_2/piper_x_driver_observer` | 原有驱动参数、配置文件与启动选项 | 经下述原生参数导出/launch 适配；不改驱动实现 |

内部消费者采用独立实例名，避免多个订阅器重名；程序接口可显式传 `node_name`、
`config_file`、`config_key`。设备绑定参数不会接受与调用方声明不同的值。
Nero/Piper CLI 支持 `--ros --ros-args -p config_file:=FILE`；非 ROS 使用不因此启动节点。
`robot_application_toolkit` 的 SpaceMouse launch 接受同一个 `config_file`，并把选中的
原生节点参数交给未修改的 spacenav 驱动。默认启动行为仍需显式调用该遥操 launch；
工位 bringup 不会新增遥操命令生产者。

原生/C++ 节点无需导入 Python 配置管理器。launch 可调用
`robot_runtime_common.cli.native_parameters(FILE, '/full/node/name')`，或导出标准文件：

```bash
robot-config --config-file FILE --node /spacenav --output /tmp/spacenav-params.yaml
ros2 run spacenav spacenav_node --ros-args --params-file /tmp/spacenav-params.yaml
```

机器人 SDK/原生驱动仍拥有专用 CAN、启动和控制配置。工位清单选择已有配置文件和
启动参数，不把底层运动控制伪装成可自动恢复的通用参数；Piper 的 `observe` 启动模式
保持只读且不可在线改为控制模式。CAN 接口恢复/固件报警处理仍独立于本配置层。

## Redis 服务、实时状态和恢复

默认清单启用 `services.robot_status_redis.enabled`。先启动本机 Redis 服务器，再运行：

```bash
ros2 launch mmc_coin_battery_station bringup.launch.py mode:=sim
# 分开启动时，先启动状态服务：
ros2 launch mmc_coin_battery_station status.launch.py mode:=sim
ros2 launch mmc_coin_battery_station dashboard.launch.py mode:=sim
ros2 launch mmc_coin_battery_station sensors.launch.py mode:=sim
```

总启动顺序为 Redis 状态服务就绪 → dashboard → 相机 → 机器人接口。Redis 服务由
`launch_ros.actions.Node` 直接启动；它连接已有 Redis，不安装或管理系统 Redis daemon。
若服务无法就绪，后续阶段不会启动。对于不使用存储的独立测试，可显式关闭清单中的
服务；此时参数仍可通过文件/ROS 设置，自动持久化和状态镜像关闭。

缺省 Redis 前缀为 `<station>_<mode>_domain_<ROS_DOMAIN_ID>`；工位 launch 将相同
前缀传给所有子进程。显式 `redis_key_prefix` 需要所有相关节点一致。相机健康、工位
聚合反馈及机器人接口反馈通过后台队列写入 `feedback/<节点名>/state`，带原更新时间
和 TTL，不进入恢复文件。ROS 图像继续使用 image topics，Redis 不承载原图。
状态同步不会阻塞 ROS 回调；失联时丢弃旧样本，后续新样本可恢复。

可恢复参数位于 `parameters/<节点名>/values`。已提交值每 0.5 秒及正常关闭时保存，
服务默认每秒原子写入 `$XDG_STATE_HOME/robot_status/<prefix>/parameters.json`
（未设置 XDG 时使用 `~/.local/state`）。可在 `services.robot_status_redis` 下显式设置
`auto_save_file_path`，空字符串关闭文件快照。异常同时掉电可能丢失最后一次快照之后
的修改；需要更强持久性时由主机配置 Redis AOF。

```python
from robot_status_redis import RobotStatusClient
client = RobotStatusClient(key_prefix="mmc_coin_battery_hardware_domain_0")
entry = client.get_entry("feedback/mmc_coin_battery/camera_wrist", "state")
# 检查 timestamp/TTL 和 value.ready；存在一个 key 并不代表硬件或运动就绪。
client.shutdown()
```

服务不清空数据库、不设置全局 Redis 通知选项、不反序列化 pickle。活着的 Redis
前缀优先于快照，服务重启不会复活已删除设置；Redis 前缀完全丢失后才恢复持久项，
且保留旧时间戳。旧反馈、运动命令、使能请求均不会恢复。

完整通用接口与参考实现的差异见
[相机节点](../third_party/industry_cv/ros2/industry_cv_ros/README.md)、
[配置管理](../third_party/robot_application_toolkit/ros2/robot_runtime_common/README.md)、
[Redis 服务](../third_party/robot_application_toolkit/ros2/robot_status_redis/README.md)。
