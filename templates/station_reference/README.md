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
启用的 Redis 状态服务 → sensors → robots 的实际就绪顺序启动。
Dashboard 并行运行，启动失败或关闭界面不阻止控制器运行。ROS domain 由工位配置
统一传入，子模块继承；同款机械臂用各自 namespace 区分，控制器可独立 headless 运行。
配置管理与状态存储使用机器人应用工具库的独立通用包；相机直接 launch
`industry_cv_ros` 的 RTSP/USB 节点。默认仿真，显式硬件模式也不自动
使能。相机原始图像、压缩预览和健康状态由同一设备所有者发布；标定消费者订阅 ROS。
Dashboard 的自检与保持操作使用 ROS 服务。机器人型号、CAN 接口、现场相机地址、
轨迹和标定不写入参考包，控制器仍运行于各自依赖环境。

抽取验收：包内不包含 `mmc_coin_battery`、电池/PCB 配方、用户绝对路径、真实设备地址、实际标定；单独安装可导入核心，非 ROS 测试不导入 rclpy；公共修改同时运行所有使用工位的契约测试。

独立安装需要同一依赖清单解析出的 `robot_runtime_common`、`robot_status_redis`
以及本包三个 wheel；当前不能假定前两个包已发布到公共包索引。构建脚本可用
`python scripts/runtime_projects.py` 获取依赖源码目录。核心不需要本站应用、
控制器、视觉包或 ROS；ROS 适配器另需部署环境提供 `rclpy` 和标准消息包。

`tests/ros/test_reference_portability.py` 是独立工位契约用例，可复制到仓库外，
在仅安装上述三个 wheel 和 pytest、另接入系统 ROS 的环境运行。它不导入本站
应用，分别从临时 JSON 创建两个工位，接收四轴、七轴及两轴的合成反馈，检查
相同机器人 ID 在不同命名空间中的隔离、错误／失联／过期反馈、自检服务、
任务注册及请求缓存隔离，并核对节点没有控制客户端或运动发布者。
测试须显式设置 `MMC_TEST_ROS=1`、空闲 `ROS_DOMAIN_ID` 和
`ROS_LOCALHOST_ONLY=1`；Redis 在此测试中关闭，不连接现场设备。
这证明只读运行包可复用，不代表第二个实际工位或运动流程已验收。

设备扩展使用 `DeviceAnnouncer` 声明 `/<station_id>/devices`，已有 `DeviceSubscriber`
按类型动态订阅，分别报告实例存活与实际数据新鲜度；重复身份、错误类型、失联及
过期不会触发动作。`station_runtime.ros_device` 可为现有 ROS 驱动附着声明。
包内 `data/cyclonedds.xml` 为多进程部署提供 0–99 自动参与者编号范围；部署方显式
设置 `CYCLONEDDS_URI`，不在导入包时修改进程环境。机器人控制事务位于独立的
机器人应用库及 `robot_application_interfaces`，参考包只使用公开 ROS 契约。

显式实验可用 `FiniteDiagnosticProcess` 管理独立只读记录子进程。调用方提供
记录命令、全新的报告／日志路径和有限时限；构造与导入不启动进程。记录器必须
自行遵守只读与有限时长约定。它在独立进程会话中运行，主实验抛出异常时仍等待
记录结束；后台等待器在总时限到达时仅向该子进程发送一次 SIGINT，另有有限
收尾等待，不强杀或反复发送信号。仍存活的进程明确返回 `still_running`，
不得据此重启记录器。调用方继续保留和审计该进程身份。

就绪报告 `observing` 只用于启动记录，不能作为运动准入。完整结束同时要求
子进程退出码为零和新报告 `observed`，启动或截止时间失败仍保留；主实验异常
不会被记录成功覆盖。这项工具不申请机器人租约、不改变停止／恢复、不代替
控制执行器或 ROS 健康检查，也不把记录完成解释为实体运动成功。
