# 通用相机、统一配置与 Redis 状态服务

目标为用户要求的四项统一化工作；本计划不以兼容旧入口或少量单元测试代替完整迁移。
参考 `robot_dc` main 的 `camera_node`、`common`、`robot_status_redis`，本次读取版本
`94d4030db170edaa986b8d1243fd8ae27d45cffd`。

## 交付与验收清单

- [x] `industry_cv` 提供可独立 `ros2 run` / `ros2 launch` 的
  `camera_node_rtsp`、`camera_node_usb`；工位 launch 直接启动这两个节点。
- [x] 视觉核心保留无 ROS 导入能力；ROS 相机共用帧发布、健康、控制、预览与快照实现，
  RTSP/USB 采集分别复用现有 acquisition，新增相机类型不复制节点主体。
- [x] 对照旧相机的参数、原图、新帧发布、Web 预览/控制、快照和重启入口逐项验证；
  记录必要差异（凭据、失败/过期、阻塞退出、帧率/质量配置），不静默删除能力。
- [x] 在机器人应用工具库中提供独立通用配置包，保留 YAML、点路径查询、shared、
  多机器人配置、环境变量和显式相对路径；去除按用户目录猜测配置及全局单例串配置。
- [x] 列出本站所有 ROS 节点、启动前置/就绪节点、订阅客户端及运行中的依赖节点；
  统一配置入口、ROS 参数覆盖、校验、可变/需重启语义以及参数保存方式。
- [x] 机器人应用工具库提供可直接 launch 的 `robot_status_redis`：ROS CRUD 服务、
  无 ROS 的 Python 客户端、namespace/key 隔离、时间信息、变更通知、自动保存/恢复、
  Web 状态查询；真实 Redis 下验证跨进程与重启恢复。
- [x] 参数保存与瞬时反馈有明确生命周期；不恢复运动命令、使能请求或伪装新鲜反馈。
  Redis 启动不 flush 数据库、不修改共享服务器全局通知设置。
- [x] 工位运行接入新节点和统一配置/状态通道；逐步增加设备无需改业务代码。
- [x] 核心/依赖测试、隔离 DDS、原生 Redis 集成、ROS 构建、干净 wheel 与仓库外
  安装运行均通过；可行时用已有真机相机验证迁移，机械臂保持只读及原故障边界。

## 组织与依赖方向

- `industry_cv/ros2/industry_cv_ros`：可选 ROS 包，`cameras/` 下区分公共节点、
  RTSP、USB 和 Web 适配；视觉 Python 核心不导入 ROS。
- `robot_application_toolkit/ros2/robot_runtime_common`：配置读取、类型化节点参数、
  环境/路径处理；不包含机器人控制和工位业务。
- `robot_application_toolkit/ros2/robot_status_interfaces`：独立 ROS 服务定义。
- `robot_application_toolkit/ros2/robot_status_redis`：通用状态/参数存储及 ROS/Web 入口。
- `station_runtime`：工位设备清单、依赖解析、启动编排和声明适配；不再拥有相机采集节点。

## 当前证据

已读取三个参考包及现有工作树。参考 Redis 节点启动时调用 `flushdb()`，客户端全局
单例会混用连接/前缀，自动保存包含不受限 pickle 反序列化；这些不是应保留的行为。
旧配置管理器的环境变量未定义时保留占位符，并隐式搜索用户目录，改为明确失败及显式路径。
当前主机未安装 Redis 可执行文件；先准备独立测试实例，不修改现有机器人控制或全局数据库。

## 第一阶段记录：独立包实现（后续迁移已在第二阶段完成）

已经增加 `industry_cv_ros`、`robot_runtime_common`、`robot_status_interfaces`、
`robot_status_redis` 四个 ROS 包。两个相机入口直接 `launch_ros.actions.Node` 启动，
不通过工位 Python 模块；相机代码复用视觉核心 acquisition。Redis 服务同样提供
独立 launch，兼容参考 CRUD 的 `ns/key/value` 字段；私有凭据仅通过环境读取。

已验证的范围：

- 4 个新 ROS 包的隔离 colcon 构建通过。
- 新包配置/原生 Redis/ROS/相机测试首轮 18 项通过；其中 3 项实际使用新 launch
  文件启动 RTSP、USB 仿真和 Redis 节点，验证 DDS、HTTP、快照、停止/重启、参数
  拒绝及已提交参数保存。另新增 Redis Web 查询/删除实测并通过。
- 根仓库 `bash scripts/test.sh`：171 项；原有独立 DDS/浏览器检查：12 项通过。
- 视觉核心：106 项；原有及新模块 lint/format 检查通过。
- 核心视觉与三个 Python ROS 包 wheel 构建成功；仓库外新环境中的核心安装检查、
  资源读取及新模块导入通过。使用显式 CycloneDDS/loopback 配置后，仓库外安装环境
  的完整新包测试 19 项通过，包含直接 launch、DDS、HTTP 和原生 Redis。
  首次干净环境使用默认 FastDDS 时相机 DDS 接收超时，此配置未验收。

第一阶段留下的工作（已在下述第二阶段完成）：

1. 工位 `sensors`/`camera` launch 仍启动旧 `station_runtime.ros_camera`，需要改为新节点
   并保留独立设备声明、原有话题/健康契约及真机独占锁。当前真机进程未切换。
2. 盘点并迁移工位的 dashboard、观察、声明、就绪、旧反馈、内部订阅节点，以及工具库
   和当前机器人 ROS 桥的参数入口；只增加通用包不等于“所有 node 已统一”。
3. 更新依赖解析、bootstrap、ROS 构建和安装说明；工位 launch 接入直接启动的 Redis
   服务和参数保存/状态通道，模式/domain 前缀隔离，保持机器人不自动使能/运动。
4. 完成迁移后的整套仓库外安装运行、工位隔离启动、三路真机相机复测及逐项验收。

统一配置迁移要处理现有 `workstation.json` 中机器人命令参数的延后环境展开：
这些 `${VAR}` 目前在读取设备 env 文件后才由 robot_process 展开，不能让新的通用
配置读取提前要求所有未选设备的环境变量。节点参数选区应独立解析，启动行为保持显式。

第一阶段结束时目标保持 active，没有以独立包测试代替工位迁移。


## 第二阶段：工位迁移、真机只读验证与安装验收

工位 sensors/camera launch 已改为直接启动通用 RTSP/USB 节点，设备声明独立运行；
旧相机实现退役。配置覆盖本站观察、dashboard、声明、就绪、前置检查、旧反馈适配、
内部图像/机器人消费者及 Nero/Piper ROS 桥、Piper 只读观察、SpaceMouse 遥操。
原生 C++/驱动通过同一配置选区导出标准 ROS 参数；底层 CAN/控制模式保持原有接口。
完整节点清单、配置覆盖顺序与需重启边界见 [统一节点配置](../docs/node_configuration.md)。

总启动增加状态服务就绪门控，显式关闭时保留无 Redis 的独立测试入口。相机参数保存
只接受已提交的可变允许项；后台镜像保存带原时间和 TTL 的瞬时反馈，快照不包含反馈。
在实际 launch 中修复环境文件加载晚于 LaunchContext 环境快照的问题，显式传递所选
相机需要的变量。USB 配置现在显式选择稳定设备标识；不再猜测第一个视频设备。
Piper 只读反馈失效分支中的 NumPy 标量 JSON 序列化问题在传输边界修复，未改控制算法。

2026-12-04 本轮验收：

- 本站 `bash scripts/test.sh`：173 项通过，包含静态检查、Redis 阶段门控及环境注入回归。
- 完整隔离 DDS/浏览器：13 项通过；通用相机/配置/原生 Redis/DDS：21 项通过。
- 视觉核心：106 项及 lint/format 通过。机器人应用库：56 项通过、2 项需显式开启的
  控制器集成跳过；其原生 ROS 遥操两项已独立通过。本轮另直接 launch SpaceMouse，
  验证统一配置选择，关闭原生驱动且没有机器人服务。
- Nero/Piper ROS 桥与只读观察此前 4 项通过；序列化和镜像收尾后 Piper 观察两项复测通过。
- 相关 8 个 ROS 包在仓库外进行非 symlink colcon 构建并通过。9 个 Python 包从干净
  源码构建 wheel，在新仓库外环境安装，依赖检查和所有模块来源检查通过。
- 安装后的通用包 21 项测试通过，包含直接 launch、DDS、HTTP、原生 Redis 跨进程
  通知及参数恢复。首次使用 pytest importlib 导入模式时，multiprocessing 子进程
  无法导入测试模块；使用正常测试模块导入方式后通过，未修改产品实现规避问题。
- 安装后的工位 status/dashboard/sensors 三组 launch 在隔离域运行通过，三路仿真
  原图各收到至少 8 帧，HTTP、Redis 瞬时反馈和参数快照正常。安装后 CLI 保持
  `board_to_board` planned、不可执行；视觉包资源和 CLI 检查通过。
- 真机三路相机已切换为新节点、控制台采用新配置；本机 Redis 状态服务已运行。
  30 秒原图各收到 148/148/149 帧，约 4.93 Hz，最大帧间隔小于 0.21 秒；每路只有
  一个发布者。腕部为 1280×720，固定/全景为 1920×1080，时间戳全部不同。
  新终端默认 domain 0，实测能列出相机、两台机器人及 SpaceMouse topics。
- 相机与工位状态已镜像到 Redis，实测年龄小于 0.11 秒；磁盘快照只有三台相机的
  允许参数。Nero/Piper 控制服务未因配置迁移重启，实时反馈经只读工位汇总进入存储。

运行证据保存在本地忽略目录 `.runtime/unified-nodes`，不提交设备路径、凭据或记录。
真机相机、状态通道和参数保存通过不代表运动验收：Nero 振动报警、Piper 固件示教
状态原样保留，SpaceMouse 的实体轴/按键操作尚未验收；没有发送使能或运动命令。
Redis daemon 本次为用户态进程，系统级安装/开机服务不属于本次实现；启动前仍需
按文档准备 Redis。生产搬运/装配任务保持 planned。
