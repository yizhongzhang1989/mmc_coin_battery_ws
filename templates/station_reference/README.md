# 工位参考模板

此目录是公共能力的参考来源，包含可独立安装的 `station_runtime` 包。本站直接使用该包，避免在本站业务目录中积累通用基础代码。当前无需额外远端仓库或子模块即可构建。

新工位建议只建立自己的应用包、配置、配方、场景计划和测试，引用同一运行包版本；不要把电池流程变成模板默认行为。创建步骤：

1. 创建新的工位 repo，保留 ros2、config、plans、tests 和开发脚本这些目录约定。
2. 将本参考包作为初始参考来源；当第二个实际工位出现时，优先将它抽取为独立共享仓库/包，通过子模块或发布版本供两个工位引用，不分别维护复制件。
3. 新建 `<site>_station` ament_python 包，依赖 station_runtime；注册本站 TaskSpec，定义 station_id、机器人 namespace 和现场配置。
4. 保留无 ROS 核心测试及隔离 DDS 测试，为本站添加独立工位场景计划。
5. 按 config/dependencies.json 的机制接入所需公共依赖，固定经过本站验收的版本。

该参考包的任务分发器目前只支持同步只读 self_check；dashboard 另提供显式 ROS 保持请求。执行型任务、调度、持久幂等、多机器人资源与恢复需要按文档扩展，不能只把 TaskSpec.implemented 改成 true。

参考包另提供通用 ROS 启动编排、就绪检查、相机订阅和状态 dashboard。
工位通过自己的 JSON 清单声明相机、控制器依赖及可选应用模块；按
启用的 Redis 状态服务 → dashboard → sensors → robots 的实际就绪顺序启动。
配置管理与状态存储使用机器人应用工具库的独立通用包；相机直接 launch
`industry_cv_ros` 的 RTSP/USB 节点。默认仿真，显式硬件模式也不自动
使能。相机原始图像、压缩预览和健康状态由同一设备所有者发布；标定消费者订阅 ROS。
Dashboard 的自检与保持操作使用 ROS 服务。机器人型号、CAN 接口、现场相机地址、
轨迹和标定不写入参考包，控制器仍运行于各自依赖环境。

抽取验收：包内不包含 `mmc_coin_battery`、电池/PCB 配方、用户绝对路径、真实设备地址、实际标定；单独安装可导入核心，非 ROS 测试不导入 rclpy；公共修改同时运行所有使用工位的契约测试。

设备扩展使用 `DeviceAnnouncer` 声明 `/<station_id>/devices`，已有 `DeviceSubscriber`
按类型动态订阅，分别报告实例存活与实际数据新鲜度；重复身份、错误类型、失联及
过期不会触发动作。`station_runtime.ros_device` 可为现有 ROS 驱动附着声明。
包内 `data/cyclonedds.xml` 为多进程部署提供 0–99 自动参与者编号范围；部署方显式
设置 `CYCLONEDDS_URI`，不在导入包时修改进程环境。机器人控制事务位于独立的
机器人应用库及 `robot_application_interfaces`，参考包只使用公开 ROS 契约。
