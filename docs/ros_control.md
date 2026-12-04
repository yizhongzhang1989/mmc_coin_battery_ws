# ROS 控制事务与机器人接入

本站标定、运动观察和恢复客户端均使用 ROS：状态订阅 `N/state`，控制调用 `N/control`。
`N/control` 使用 `robot_application_interfaces/srv/Control`，由机器人应用库提供通用
传输实现，Nero/Piper 原生 ROS 桥直接调用自己的控制器方法；中间没有 HTTP 转发。
图像、机器人反馈和设备发现仍使用 topic。事务服务用于有回复的租约、运动接受、
参数及坐标操作；运动终态通过现有状态 topic 或 `motion` 查询读取。

## 构建和接入

```bash
bash scripts/bootstrap_controllers.sh
bash scripts/build_ros.sh
source scripts/env.sh
```

构建从 `config/dependencies.json` 解析机器人应用库内的接口包，不依赖相邻工作树。
每个使用控制服务的进程都需 source 本站 overlay；只 source `/opt/ros/humble` 不包含
该自定义服务。已运行旧进程不会自动获得新接口，须在现场安排重新启动相应服务。
本次开发没有重启真机服务。

新控制器只需提供相同的通用控制方法和真实状态，使用自己的控制权上下文：

```python
from robot_application_toolkit.ros_control import RosControlServer

# node 必须运行在该机器人的独立 namespace，并由 executor 驱动。
server = RosControlServer(node, controller, control_scope=controller_control_scope,
                          callback_group=reentrant_group)
# 退出时先停止 executor，再 server.close()。此适配器不启动或使能硬件。
```

适配器不会实现 SDK、运动学、控制互锁或虚构不支持的能力。控制器必须在每次修改
状态/运动/参数时验证租约，在自身控制循环中执行租约过期保持；已有 Nero/Piper
保留原实现。控制器不提供的方法返回 `UNSUPPORTED_CAPABILITY`。服务 callback
需要可重入回调组与足够的 executor 线程，避免运动准备阻塞续租；控制器自身负责
线程安全和停止优先级。

客户端直接使用 namespace：

```python
from robot_application_toolkit.ros_state import RosRobotClient

with RosRobotClient(namespace="/cell/arm") as robot:
    info = robot.info()  # 只读握手，绑定服务器实例
    state = robot.state()  # ROS topic，过旧反馈拒绝
```

也可使用发现 topic 提供的声明：

```python
robot = RosRobotClient.from_device(descriptor, mode="hardware")
```

声明须含 `topics.state`（`std_msgs/msg/String`）和 `services.control`
（`robot_application_interfaces/srv/Control`）及其绝对端点名。不要求具体机器人型号、
轴数或固定 namespace。创建客户端和发现新设备都不获取租约、不使能、不发送运动。

具体执行者仍须显式获取 `acquire_control(owner, ttl_s)`，持续续租并完成工位互锁，
再调用原有 `movej/movel/...`。返回运动 ID 仅代表接受，`wait()` 检查控制器的实测
终态。租约、互锁与任务验收要求见 [接口契约](contracts.md)。没有新增生产运动任务。

## 请求与失败语义

| 字段 | 作用 |
| --- | --- |
| schema_version | 整数 1 |
| request_id | 每个事务唯一身份，允许字符为字母、数字、下划线、连字符，至多 128 字符 |
| server_instance | 服务每次启动的新身份；修改操作必须与当前实例一致 |
| operation / payload_json | 允许列表内的方法及 JSON 参数；拒绝非有限数值和任意属性访问 |
| control_token | 控制器签发的租约令牌，每个请求显式传递；不写入发现声明或日志 |
| deadline_unix | 最多未来 30 秒，服务开始处理前拒绝过期请求，跨机须同步时钟 |

读操作可用空实例完成握手；后续会话固定实例。服务重启后拒绝旧会话，客户端不自动
重新获取控制权。使能、失能、运动、设置、坐标、续租及释放均要求令牌；`stop` 可由
外部调用，并沿用控制器“撤销原拥有者、保持当前位置”的行为。它不等于失能或硬件急停。

修改请求缓存 60 秒，最多 4096 条；同 ID/同内容返回已有结果或 `IN_PROGRESS`，
同 ID/不同内容拒绝。缓存满时拒绝新请求，不驱逐仍在执行的请求。旧请求过期后即使
缓存被回收也不会执行；服务器检测到墙钟与单调时钟偏移超过 0.5 秒时拒绝新的修改。
此时仍有原 ROS stop 服务和控制器本地看门狗；恢复需显式重建服务器/会话。

客户端不自动重试。超时抛出包含请求 ID 的“结果未知”；可通过 `request_status(id)`
只读查询原结果，再核对真实状态。查询未知不代表请求没有执行。运动接受和缓存结果
不是动作当前状态，恢复时仍需查询 `motion(id)` 与新鲜反馈。意外服务异常同样保留
`RESULT_UNKNOWN`。服务和客户端关闭都不会自动移动机器人。

参数请求原样传递 `revision`，由控制器拒绝并发修改；坐标事务沿用控制器原有互锁和
版本更新，不新增不受保护的坐标写入口。该服务不用于硬实时伺服，既有标准 ROS
action/topic 保留；它们与新事务共用控制器租约，活动租约阻止无令牌旧生产者接管。

## 标定与恢复

现场计划使用 `robot_namespace`，不再需要 `robot_url`。旧计划中的 URL 不用于连接。
采图控制、续租、设置及坐标读写均经 ROS；清理使用 `robot.fork()` 建立独立 ROS
executor，保留原服务身份和令牌。先核对拥有者，再停止、核对/恢复本次监测，最后释放。
恢复期间保持原续租线程运行，失败动作不会因清理成功而改成成功。

ROS 通信丢失时没有 HTTP 回退或自动重发；报告保留 `cleanup_failed` 和恢复需求，
控制器依靠原租约过期保持机制收敛到保持状态。不能仅凭等待租约超时声称现场已恢复。

## 已验证与限制

隔离 DDS 下已使用 Nero/Piper 实际仿真后端验证：租约竞争、无令牌/错误令牌拒绝、
运动实测终态、停止取消、独立清理客户端、外部停止撤销租约、租约过期以及服务重启
拒绝旧会话；Piper 另验证参数修订号拒绝及恢复。测试禁止 HTTP 连接，并注入迟到响应
验证结果未知、只读查回和没有动作重发。这些结果不是硬件运动或精度验收。

控制器原有 HTTP API 可继续供依赖自身工具使用，但本站运行节点不以它作为命令
旁路。浏览器到 dashboard 的 HTTP 是界面入口；dashboard 到设备使用 ROS。
