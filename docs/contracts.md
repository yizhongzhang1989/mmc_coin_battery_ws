# 接口、状态与数据约定

## 已实现 v1 诊断接口

| 入口 | 行为 |
| --- | --- |
| `station-cli catalog` | 输出任务目录和 implemented 标记 |
| `station-cli plan board_to_board` | 输出不可执行的实验需求与阶段 |
| `station-cli self-check` | 使用包内 mock 配置，返回终态 JSON |
| `station-cli run TASK --request-id ID` | 本地只读分发，未实现任务明确拒绝 |
| ROS `/<station_id>/status` | `std_msgs/String` JSON，RELIABLE / VOLATILE / depth=1，5 Hz |
| ROS `/<station_id>/self_check` | `std_srvs/Trigger`；success 对应诊断结果，message 为任务结果 JSON |

状态含 `schema_version`、`station_id`、`mode`、`motion_enabled=false`、`diagnostics_ok`、每台机器人诊断及 `last_result`。`diagnostics_ok` 只证明当前配置机器人有合法、及时、connected 且无 errors 的反馈。它不判定机器人使能、command_ready、速度稳定、夹具状态、TCP、碰撞或工艺条件。

`motion_enabled=false` 表示本站未提供运动执行能力，不代表外部控制器或实体机器人已经失能；真实机器人使能状态由第三层负责。

任务结果含 `request_id`、`task`、`state`（succeeded/failed/rejected）、`code`、`mode`、`details`。代码为 `OK`、`DIAGNOSTICS_FAILED`、`UNKNOWN_TASK`、`NOT_IMPLEMENTED` 或 `REQUEST_ID_CONFLICT`。命令行成功退出 0，拒绝、诊断失败或输入错误退出 2。计划命令成功只表示读取了计划。

当前分发器同步、单线程，只执行短时只读任务，无队列和运行中任务。最近 128 个请求 ID 在单个进程内去重，同 ID 同任务返回原结果，不刷新自检；新自检应使用新 ID。同 ID 不同任务拒绝。进程重启或缓存淘汰后不保证去重。ROS Trigger 每次生成新 ID。此实现不是生产任务的持久幂等协议。

## 控制器反馈

对每个配置 namespace 订阅 `/state`，类型与 QoS 遵循外部统一接口。首版校验 `connected` 布尔值、`errors` 数组、有限非负 `feedback_age`、非空唯一关节名以及等长有限 positions/velocities/efforts 数组；不把目标数组当作测量。

超时使用本机单调时钟；有效年龄为“收到后的经过时间 + 控制器报告的 feedback_age”。达到配置 timeout 即失效。错误数据会覆盖上一次好数据，不继续使用旧的“正常”状态。当前无源时间戳、序列号校验，网络积压/重放无法单靠接收年龄识别；这是诊断接口边界，后续运动门控还需消息时间和端到端反馈校验。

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
