# ROS 节点与设备接入

工位节点之间以 ROS 2 DDS 传输数据。公共发现实现位于 `station_runtime`，设备驱动
继续留在外部库。所有参与者必须使用相同 `ROS_DOMAIN_ID`；本站环境默认 42，现场
已有服务可能使用 0，应显式选择。发现不会跨域，也不会启动、使能或移动机器人。

`source scripts/env.sh` 同时选用包内 Cyclone DDS 配置，将自动参与者编号范围设为
0–99，避免多进程工位碰到默认编号数量限制。已有 `CYCLONEDDS_URI` 优先，不覆盖
部署方配置；各节点应使用兼容的发现范围。仓库外安装后可在启动任何 ROS 节点前设置：

```bash
export CYCLONEDDS_URI="$(python -c 'from importlib.resources import files; print(files("station_runtime").joinpath("data/cyclonedds.xml").as_uri())')"
```

这是 DDS 进程参与者的范围，不是设备或关节数量上限；更大的部署需统一规划 DDS
发现配置及端口空间。`ROS_LOCALHOST_ONLY=1` 只适合本机隔离测试，跨机器部署不可沿用。

## 新设备如何加入

设备拥有者发布标准数据 topic，并在 `/<station_id>/devices` 发布自身声明。
相机 launch 已在相机节点中自动声明；机器人 launch 同时启动只读声明适配器。
已有驱动不需要修改，可单独运行适配器声明它现有的 topic。适配器只发布元信息，
不会生成假的传感数据，也不会连接硬件。

例如已有温度驱动发布 `/cell/temperature`，将下面内容保存为本地 JSON：

```json
{
  "station_id": "mmc_coin_battery",
  "id": "ambient_temperature",
  "kind": "sensor",
  "topics": {
    "temperature": {
      "name": "/cell/temperature",
      "type": "sensor_msgs/msg/Temperature",
      "qos": "sensor_data",
      "max_age_s": 2.0
    }
  }
}
```

```bash
source scripts/env.sh
export ROS_DOMAIN_ID=0  # 必须与设备驱动一致
"$MMC_STATION_PYTHON" -m station_runtime.ros_device --descriptor LOCAL_DEVICE.json --mode hardware
ros2 topic echo /mmc_coin_battery/devices --qos-durability transient_local
```

机器人声明可选 `presentation`：`dependency` 为依赖清单键，`package` 为该依赖内的
Python 包，`dashboard_url` 为本机控制器页面。标定控制台据此读取包内 `assets/model`
和 `web/vendor` 原始资源；这些字段不授予运动权限，缺少模型不阻止标准状态接入。
默认 launch 自动填写；新增型号可逐步接入，无须固定机器人或相机数量。

已有 dashboard 与本站观察节点会自动接收后来声明的设备；无需重启它们。dashboard
增加对应卡片，`/<station_id>/status` 的 `devices` 增加每个数据流的实收状态。
相机使用 `kind=camera`，必须声明 `image: sensor_msgs/msg/Image`，可另声明
`preview: sensor_msgs/msg/CompressedImage` 以显示预览。

新机器人使用 `kind=robot`，必须声明 `state: std_msgs/msg/String`，内容遵循
[控制器反馈契约](contracts.md)。关节使用 `sensor_msgs/msg/JointState`，末端位姿
使用 `geometry_msgs/msg/PoseStamped`；topic 名称由声明指定，不要求机器人型号或
固定关节数。可以声明 `services.stop = {"name": "/new_arm/stop", "type": "std_srvs/srv/Trigger"}`，
由用户在界面显式发出保持请求。自动发现本身不调用该服务。

已有配置内的机器人可以不启动控制器，仅附着声明：

```bash
"$MMC_STATION_PYTHON" -m station_runtime.ros_device \
  --config ros2/mmc_coin_battery_station/config/workstation.json --id arm_piper --mode hardware
```

不要同时为同一设备运行两个声明适配器。自主声明的节点可以直接使用公共 API：

```python
from station_runtime.devices import topic_endpoint
from station_runtime.ros_devices import DeviceAnnouncer, DeviceSubscriber

# node 是调用方已创建、正在 spin 的 rclpy Node。
owner = DeviceAnnouncer(node, {
    "station_id": "mmc_coin_battery", "id": "ambient_temperature",
    "kind": "sensor", "mode": "hardware",
    "topics": {"temperature": topic_endpoint("/cell/temperature", "sensor_msgs/msg/Temperature")},
})

# 消费者不依赖设备型号或预先列出所有 ID；可按 kind、role、消息类型选择业务处理。
reader = DeviceSubscriber(node, "mmc_coin_battery", "hardware",
    on_message=lambda device, role, message: handle(device, role, message))
# 仅查看设备目录、由业务客户端自行读取数据时，避免重复订阅全部数据流。
catalog = DeviceSubscriber(node, "mmc_coin_battery", "hardware", subscribe_data=False)
# 退出时 reader.close(); owner.close()，然后销毁 node。
```

`subscribe_data=False` 保留设备发现、冲突和超时检查，数据流报告 `not_subscribed`，
不表示数据新鲜度；此模式不能同时指定 `on_message`。退出时也需调用 `catalog.close()`。

订阅方需要安装对应 ROS 消息包。缺少消息包时该流报告 `unsupported_type`，其它
设备继续工作。真实发布者的类型与声明不符时报告 `topic_type_mismatch`，不会把该流
判为正常数据。自定义类型也使用 `package/msg/Type`；跨语言发布者使用同一契约。
图像、IMU、温度、力矩等优先采用 ROS 标准消息，单位和坐标由对应消息契约定义。

## 声明和失效契约

声明是 `std_msgs/msg/String` JSON，QoS 为 RELIABLE / TRANSIENT_LOCAL / KEEP_LAST 64。
每个声明者独立持有 publisher，晚加入读者可收到其保留声明；默认每 0.5 秒更新，
不是集中配置服务。`DeviceAnnouncer` 自动添加：

| 字段 | 语义 |
| --- | --- |
| schema_version | 当前为整数 1 |
| instance_id | 每次启动生成新身份；端点在同一实例内不可改变 |
| sequence | 每次声明严格递增，重复包不能刷新存活时间 |
| issued_unix | 发布主机 Unix 时间，分布式部署须同步时钟 |
| ttl_s | 默认 2 秒，允许 `(0, 30]`；按接收单调时间及源时间检查 |
| kind / mode | camera、sensor、robot；sim 或 hardware，不混用模式 |
| topics | 角色到 name/type/qos/max_age_s 的映射，1 至 32 项 |

同一 ID 的两个存活实例产生 `conflict`，动态消费者取消该设备订阅；原实例过期后
才能接受剩余实例。过期声明为 `offline`，不能用保留包复活。目录最多保留 512 个
实例；达到容量时回收过期条目，活跃实例超限明确拒绝。

声明存活与数据新鲜分开报告：`online` 仅说明声明者仍在，`topics.<role>.fresh`
还要求收到实际消息且未过期。带 Header 的消息检查源时间和时间递增；机器人 state
校验结构、connected、errors 和 feedback_age，提供 timestamp 时也校验；已知后端
模式与声明不一致时拒绝，`simulation` 与 `sim` 视为同一仿真模式。图像还检查尺寸与
字节布局，压缩预览拒绝空数据。没有源时间
的普通消息只证明近期收到消息，不能证明底层测量刚发生。传输检查不代替标定或测量
质量验证。设备故障或数据停止不会被声明心跳掩盖。

现有工位自检仍检查明确配置的必需机器人；临时发现设备展示在 `devices`，不会自动
改变配方必需资源、允许的动作或运动授权。新生产设备须通过配置与工艺验收纳入。

## 控制接口

机器人声明可包含 `services.control`，类型为 `robot_application_interfaces/srv/Control`。
标定运动、租约、参数与恢复已使用原生 ROS 事务服务，接入方式见
[ROS 控制契约](ros_control.md)。控制权和失败恢复条件不因自动发现而放宽。

旧控制器可以只声明 `state` 而不声明 `services.control`，并通过可选 `information`
提供该实例的模型/能力元数据。控制台将其显示为只读设备，不猜测控制服务路径，
命令客户端在发出任何 ROS 请求前拒绝控制操作；新鲜故障状态仍可用于诊断显示。
`station_runtime.ros_legacy_feedback --config LOCAL_CONFIG --id ROBOT --mode hardware`
只读取本机旧 API 的信息并声明已有 ROS 状态；仅对没有状态发布者的旧控制器显式加
`--publish-state`。该选项只允许 GET `state`/`info`，不改源时间、不伪造失联状态、不
声明停止或运动服务。恢复原生 ROS 控制前须停止对应只读声明，避免实例冲突。
