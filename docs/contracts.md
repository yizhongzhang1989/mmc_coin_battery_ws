# 接口、状态与数据约定

ROS 总启动的 `ready` 表示前一阶段已提供新鲜的就绪证据；不要求机器人已使能，
不代表运动、标定或工艺已验收。启用的 Redis 状态服务先就绪，然后依次启动
全部传感器和机器人服务；Dashboard 并行启动，不参与机械臂服务的就绪门控。
工位统一指定 ROS domain，每台机械臂以独立 namespace 绑定状态和控制接口。
控制器默认 headless，Dashboard 使用相同公开接口且不拥有控制器生命周期；详见
[运行身份契约](runtime_identity.md)。配置与持久化契约见[统一节点配置](node_configuration.md)。
图像接口、分组 launch、独占规则和超时／退出语义见[启动契约](startup.md)。

## 已实现 v1 诊断接口

设备动态声明 topic、实例/失效语义和标准数据消息契约见
[ROS 设备接入](ros_devices.md)。工位状态中的 `devices` 是动态发现的观测结果；
`diagnostics_ok` 仍只按显式配置的必需机器人计算，不因设备自动发现而授权新动作。

| 入口 | 行为 |
| --- | --- |
| `station-cli catalog` | 输出任务目录和 implemented 标记 |
| `station-cli plan board_to_board` | 输出不可执行的实验需求与阶段 |
| `station-cli self-check` | 使用包内 mock 配置，返回终态 JSON |
| `station-cli run TASK --request-id ID` | 本地只读分发，未实现任务明确拒绝 |
| ROS `/<station_id>/status` | `std_msgs/String` JSON，RELIABLE / VOLATILE / depth=1，5 Hz |
| ROS `/<station_id>/self_check` | `std_srvs/Trigger`；success 对应诊断结果，message 为任务结果 JSON |

状态含 `schema_version`、`station_id`、`mode`、`motion_enabled=false`、`diagnostics_ok`、每台机器人诊断及 `last_result`。`diagnostics_ok` 只证明当前配置机器人有合法、及时、connected 且无 errors 的反馈。它不判定机器人使能、command_ready、速度稳定、夹具状态、TCP、碰撞或工艺条件。

`motion_enabled=false` 描述这个只读诊断/任务分发入口，不代表外部控制器或实体机器人已经失能；真实机器人使能状态由第三层负责。独立标定控制台的显式示教不经过此任务分发器。

任务结果含 `request_id`、`task`、`state`（succeeded/failed/rejected）、`code`、`mode`、`details`。代码为 `OK`、`DIAGNOSTICS_FAILED`、`UNKNOWN_TASK`、`NOT_IMPLEMENTED` 或 `REQUEST_ID_CONFLICT`。命令行成功退出 0，拒绝、诊断失败或输入错误退出 2。计划命令成功只表示读取了计划。

当前分发器同步、单线程，只执行短时只读任务，无队列和运行中任务。最近 128 个请求 ID 在单个进程内去重，同 ID 同任务返回原结果，不刷新自检；新自检应使用新 ID。同 ID 不同任务拒绝。进程重启或缓存淘汰后不保证去重。ROS Trigger 每次生成新 ID。此实现不是生产任务的持久幂等协议。

## 控制器反馈

对每个配置 namespace 订阅 `/state`，类型与 QoS 遵循外部统一接口。首版校验 `connected` 布尔值、`errors` 数组、有限非负 `feedback_age`、非空唯一关节名以及等长有限 positions/velocities/efforts 数组；不把目标数组当作测量。

超时使用本机单调时钟；有效年龄为“收到后的经过时间 + 控制器报告的 feedback_age”。达到配置 timeout 即失效。错误数据会覆盖上一次好数据，不继续使用旧的“正常”状态。当前无源时间戳、序列号校验，网络积压/重放无法单靠接收年龄识别；这是诊断接口边界，后续运动门控还需消息时间和端到端反馈校验。

## ROS 控制事务

控制命令与租约、设置、坐标、恢复均经 `N/control` 原生 ROS 服务。参数修订和互锁由
控制器校验，客户端不重试未知结果、不回退 HTTP。服务实例变化拒绝旧会话，租约
过期仍由第三层保持并锁存。完整请求字段、错误与恢复语义见 [ROS 控制契约](ros_control.md)。

## 后续任务契约（草案，尚无 endpoint）

厂级、实验与 GPT 入口统一请求：`schema_version, request_id, station_id, task_type, recipe_id, recipe_revision, parameters, requested_by, deadline`。固定配方必须可追溯；调用方重试保留 request_id。完成：`run_id, terminal_state, error_code, completed_count, uncertain_items, evidence_uri`。

公共 ROS action `ExecuteTask` 计划提供 request、阶段反馈和终态；取消只表示提出停止，必须等相关控制器确认保持、工件状态记录完成才终止。厂级协议可桥接该接口，不绑定 MQTT/OPC UA/HTTP 中任何一种。未来另有查询/恢复接口，恢复必须显式指定校核后的工件状态。

```mermaid
stateDiagram-v2
    [*] --> Idle
    Idle --> Validating: 新任务
    Validating --> Running: 资源、反馈、标定、互锁均满足
    Validating --> Rejected: 不满足
    Running --> Succeeded: 验证完成
    Running --> Stopping: 取消、超时、反馈丢失、故障
    Stopping --> Cancelled: 已确认停止且状态已记录
    Stopping --> Faulted: 停止未确认或工件状态不确定
    Faulted --> Idle: 显式校核与恢复
```

以上是运动阶段的目标状态机，当前诊断分发不声称实现 Running/Stopping/恢复。重启后应先核对上次未终结任务并锁住自动续跑。终态成功必须基于实测动作结果与工件验证，不能以等待时间结束作为依据。

## 坐标和数据溯源

采用 m、rad、s，四元数 `[x,y,z,w]`。工位 TF 命名建议 `<station>/world`、`<robot>/base`、`<robot>/tcp`、`camera_optical`、`source_board`、`target_board`、`pcb_fixture`。控制器内部 `base_link` 通过显式变换映射，不仅更改 frame_id。

每个检测携带帧 ID、采集时间、图像尺寸、像素坐标、物理坐标是否为估计、标定 ID、质量指标；运动候选必须引用实测且验收有效的坐标变换、工具 TCP 与工件几何版本。通用视觉库的名义尺寸估计不能直接充当机器人手眼标定。

一次实验计划保存：run_id、工位和依赖提交（含 dirty 标记）、配置/配方摘要、标定版本、请求与事件、阶段时间、原始/检测图像引用、机器人反馈片段、取放计数、失败原因与最终状态。`.runtime/runs/<run_id>/` 是本地约定；记录器在后续实验阶段实现。

## cam_calib 实验契约

上述诊断节点的 `motion_enabled=false` 仅描述该诊断/任务分发入口。独立采图程序由用户
显式 `--execute` 运行，不通过 `station-cli run`，也不改变任务 implemented 标记。
采图结果 `captured` 表示实测稳定图像已保存，不表示目标到位、手眼验收、接触或搬运成功。
采图循环结束后先持久化 `stopping`；只有本次停止观察、监测恢复和租约释放全部完成，
才写入 `captured`。收尾期间的取消或续租错误仍使本次运行失败；进程意外退出留下的
`stopping` 不能作为成功或自动续跑依据，需另行核对实际控制状态。旧报告不因此规则
自动获得完整收尾证明，仍须检查其原始终态与恢复记录。
视觉修正的 `converged` 只表示相对于已记录板图像的相机位姿通过两次后续观测确认。
`accepted=false` 的标定仍是候选；误差和未验证项目必须随结果保留。

本站手眼求解输入为采图时的 `tcp_to_base`，因此工具库返回的
`hand_eye.cam2end_matrix` 在本站结果中表示**相机→该次采图 TCP**，不能仅凭字段名
解释为相机→裸法兰。求解结果同时保存 `frames`；组合坐标链、导出数字孪生或更换
控制器工具坐标时必须使用这份快照。相机→基座为“TCP→基座 × 相机→TCP”；
若动力学模型提供裸法兰位姿，应先乘采图快照中的 TCP→法兰变换。虚拟 TCP 偏置
与实际吸盘尖端标定是不同数据，不能省略前者或把它当成后者的验收。

逐相机 Gaussian 渲染使用视觉子模块的 `export_gaussian_camera_renderer`；本站提供
重建世界中的相机中心和朝向，不把相似变换尺度混入刚体旋转。内参使用 OpenCV
整数像素中心，渲染器内部转换像素中心和相机轴方向，本站不再重复转换。
每次新视角完成场景索引与排序后返回不透明黑底 PNG；离线控制流程需等待该帧，
不能用上一次图像代替当前位姿观测。文件导出、名义感知闭环和物理孪生分别记录，
渲染成功不验收相机、吸盘、尺度、遮挡、碰撞或动力学。

标定控制台使用相同 ROS 控制事务；打开页面和创建采图会话均不使能机器人。
示教需逐次明确申请控制权、确认工作区并单独使能。浏览器心跳失效、坐标变化、
控制权丢失会中断，恢复须显式操作且不续跑。重采只执行已记录并经用户核对的位姿，
保存新会话和失败事件；相机、板、机器人组合可以逐步增加。会话、时间、拟合/验证、
共享板身份和安装批次的完整约定见[控制台文档](calibration_console.md)。

`corner_contact` 的 `converged` 仅表示冻结候选轴线与板面的预测交点连续两次满足
局部误差阈值。目标角点可能被工具遮挡或被保守的工具掩膜排除，此时保存 `target_directly_observed=false`。
`physical_corner_centering_verified` 和 `controller_frame_installed` 保持 false；不能用
模型收敛、停止完成或弹簧压缩代替独立的实物居中与完整 TCP 验收。

`marker_contact` 使用冻结的完整原生板几何和唯一 `native_marker_id`，首次接近前、
每轮修正前及最终下压前均核对顶视目标。下压前重新估计腕部板位姿，要求预测轴线
仍在原收敛阈值及自由间隙内；目标消失或板位置改变则停止本次实验，不自动改选或重试。
默认要求完整原生四角；计划可显式绑定[有限部分码元策略](marker_identity_evidence.md)，
冻结完整参考、内参和固定相机 topic。该路径重新识别带哈希的当前原图，识别前后
检查双时钟帧龄不超过 1.5 秒，拒绝来源改变、重复帧和连接变化。部分匹配不会把
`target_directly_observed` 改为真，也不放宽几何、控制权和停止条件。
已知模型、光学收敛和弹簧接触不授予 `physical_marker_centering_verified`；该字段及
`controller_frame_installed` 仍为 false。合成闭环只验证软件行为，不是实物数字孪生验收。

本地采图计划可显式设置 `require_goal_success: true`，禁止普通运动与非下压接触准备
用“稳定观察停止”提前结束，必须等待控制器原有到位判定。默认 false，便于采集实测
任意位姿；该选项不改变控制器容差或延长其超时。下压仍以弹簧视觉停止为优先，保留
原有有界探测的观察停止条件，不能为等待到位而继续压缩。控制器失败后保存原始终态、
错误和当时实测位姿（不可用时为 null），不自动重试或回撤。

要求控制器成功并配置电机速度监测的 `record_only` 计划另可显式设置
`goal_wait_timeout_s`（有限数值 5–120 秒，默认 35）。它是采集器在规划路径时长
之外等待终态的上限，写入每段运动记录；不会修改控制器自己的超时、到位标准或
监测条件。超过控制器超时后仍以控制器失败为终态，不重新提交运动。接触和视觉
修正计划拒绝此选项，避免意外延长原有接触观察窗口。

纯采图可使用计划中的 `stable_observation_envelope` 选择目标附近的稳定观察点，
字段和上限见[标定计划](../plans/camera_calibration.md)。此结果不证明控制器到位，
图像始终关联实测位姿；实测 TCP 越出计划工作空间时中止，不能只校验规划端点。

采图计划的可选 `motor_velocity_limit_rad_s` 必须为有限数值，通常范围 `(0, 0.15]`。
只有显式设置观察范围的纯 `record_only` 计划允许最高 0.25 rad/s，供已核对悬空区域
的采图实验选择；接触、视觉修正和精确到位计划仍限制为 0.15。该门槛是逐帧软件
停止条件，不是硬限速，也不改变目标成功条件或将历史超限记录改为通过。
取得租约后先保存原设置，再请求控制器逐帧速度监测并等待新一代监测及新鲜电机帧
确认，期间不发送运动。启动请求响应丢失时只读核对结果，不重发请求。停止后的
五秒记录期间继续续租；只有本次监测代次、租约及全部设置一致才恢复原监测设置。

控制器可能在停止后持续报告本次监测的锁存故障。此时必须核对唯一错误与本次
事件一致、运动已终结、无其它活动操作、底层速度及附加力矩指令为零，并确认
停止后的名义目标、执行器目标、坐标、偏置及映射未变，才允许清除本次监测。
这些是指令和状态核对，不证明实体完全静止。其它故障、控制权丢失、设置或保持
指令变化均保留恢复需求，不覆盖外部状态。恢复响应丢失只读确认，不再次写入；
确认恢复后才释放租约。原动作失败始终保留，收尾失败不能返回采图成功。
停止确认优先读取同一控制器的事务状态，允许原生反馈在一秒内确认已冻结的执行器
目标及零速度、零附加力矩；期间目标声明、坐标与偏置不得改变。停止接口短暂报告 idle 时，只有
同一代次的唯一速度故障及完整保持条件匹配，才按锁存故障完成清理。
已停用监测可保留历史诊断事件；新的显式运行必须建立新代次并确认旧事件已清除。


采图执行计划可冻结 `hold_reference_revision`（非负整数）。当控制器显式捕获或清除
局部保持参考后，执行计划必须记录当前修订；旧计划在申请租约和运动前拒绝，运行中
每次反馈检查也核对修订。只读观察允许记录新参考。参考捕获不改变实测坐标或 TCP
变换，不代替到位判定和物理精度验收；停止、租约释放与失效均保留当前保持目标。
