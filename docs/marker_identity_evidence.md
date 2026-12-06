# 顶视标记遮挡时的图像身份证据

本站 `calibration.marker_identity` 提供显式的图像证据策略
`april36h11_partial_cells_v1`。它适用于当前 AprilTag 36h11、两层黑边的网格板，
调用视觉子模块完成区域投影和全字典比较；本站只规定参考绑定与质量条件。
`marker_contact` 可在冻结计划中显式选择此策略，未配置时仍要求顶视目标四角完整。
这不是新的运动入口，也不改变原有控制权、运动范围、弹簧观察和停止恢复条件。

```python
from mmc_coin_battery_station.calibration.marker_identity import (
    make_marker_identity_reference, assess_marker_identity,
)

reference = make_marker_identity_reference(
    calibration, complete_image, fixed_intrinsics, selected_marker_id,
    camera_id="fixed",
)
assessment = assess_marker_identity(
    calibration, current_image, fixed_intrinsics, reference, camera_id="fixed",
)
```

目标仍由任务的冻结板几何选择。参考只能由完整黑边、全部可靠码元、零误码且原生
方向一致的图像生成；部分相容图不能成为自己的完整参考。内参必须包含其原始
`image_size`、`camera_matrix` 和 `distortion_coefficients`。尺寸缺失时应追溯标定
输入清单，不从当前图像反推该模型的适用分辨率。

参考保存图像像素哈希、相机逻辑身份、板配置、字典字节、内参对象、策略参数及
完整观测。后续调用必须匹配这些上下文，参考内容摘要也必须一致。消费任务还需
按既有 `checked_file` 约定冻结整个参考文件的 SHA256；对象自带摘要不代替任务
提供的预期文件身份，也不认证相机数据源。

| 条件 | 本策略值 |
| --- | --- |
| 同一输入图像的区域拟合 | 排除目标四角，至少 24 个其余原生角点，全部参与 PnP，RMS ≤1 px |
| 与完整参考的固定板稳定性 | 至少 24 个公共非目标角点，位移中位数 ≤1.5 px，任一点 ≤2 px |
| 数据码元覆盖 | 36 位中至少 32 位达到视觉库原有 0.9 像素一致性要求 |
| 已知码元对比度 | 沿用视觉库白减黑 ≥40 灰度级条件 |
| 身份及方向 | 全部已知位零矛盾，整个字典及四种旋转中恰有一个相容组合，匹配冻结 ID 及原生方向 |
| 其它组合的间距 | 次近组合至少相差 7 个已知位 |
| 损坏采样范围 | 不确定单元与非黑边框单元的并集最多 8 格，四邻接连通，行列跨度各不超过 4 格 |

字典最小码距 11 在最多四个未知位时留下至少 7 位的组合距离，前提是保留位正确。
该数学关系不是图像置信概率；紧凑损坏区域也不是工具轮廓或遮挡物的实测分割。
这些限制是本站当前有限图像策略，不能用于其它字典或直接推广为物理接触验收。

结果为 `strict_code_match`、`partial_code_match` 或 `rejected`，并保存全部检查、
失败原因、原始严格识别结果、板位移和损坏格位置。`identity_evidence_accepted`
只表示满足本表条件。`native_target_corners_observed` 另行记录真实原生角点是否
齐全；部分匹配不会把它改为真，也不会改写视觉库的严格失败或填补未知码元。

`frame_freshness_verified`、`physical_marker_centering_verified` 和
`motion_authorized` 始终为 false。图像评估不读取机器人、不申请控制权、不发送
参数或运动。

## 显式运行时绑定

计划的 `corner_alignment.marker_identity` 必须恰含下列四项：

```json
{
  "reference": {"path": "LOCAL_COMPLETE_REFERENCE.json", "sha256": "FILE_SHA256"},
  "intrinsics": {"path": "LOCAL_FIXED_INTRINSICS.json", "sha256": "FILE_SHA256"},
  "image_topic": "/station/cameras/fixed/image_raw",
  "health_topic": "/station/components/fixed/health"
}
```

创建这份完整图像参考时，`camera_id` 使用这里的 `image_topic`。参考及内参文件
均按整文件哈希绑定，参考 ID、板、分辨率还须匹配任务原有的冻结目标；任务原有
参考仍要求最初两相机各有完整四角。`--check` 在打开客户端前核对字典、策略参数
和内参上下文。两条 topic 必须与计划固定相机配置一致，且只接受 hardware 模式。

采集器保存原始 PNG 哈希、订阅 topic、健康 topic、模式、连接、序号及两种主机
接收时间。运行时核对实际消费者、样本来源与计划一致，图像必须位于本次采集目录
且哈希未变；从原图重新识别，不信任报告中已保存的检测结果。识别前后均要求单调
时钟和 Unix 时钟的帧龄在 0–1.5 秒内；成功检查后不接受重复／倒退帧或连接变化。
这只绑定配置的 ROS 数据源，不认证实体相机身份，也不提供曝光时间同步。

首次接近、每轮修正及最终下压前调用同一检查，失败走现有异常停止清理，不自动
改选目标、降级到旧检测或重试运动。`marker_identity_checks` 保留原始图像评估和
运行时结果；外层可记录 `frame_freshness_verified=true`，内层的同名字段仍为 false。
部分匹配时，修正报告的 `target_directly_observed` 据实际四角检测填写，不能设为真。
这些检查只提供当前图像身份证据，不验收物理 TCP、中心接触、停止性能或运动精度。

本轮实际复核：先以 source316 的完整 ID14 图像创建参考，再评估 source317／319
六张历史原图和 source321 三张新只读原图。九张均为 33 个可靠数据位、唯一 ID14、
9 位间距，完整解码失败保留。新图有 56 个公共板角点，最大位移约 0.14–0.21 px。
这证明有限原图用例通过本策略，不证明机器人已到位、停止性能合格或吸盘已触碰中心。

后续 source327 的三组真实 ROS 只读采集通过 topic 绑定及运行时检查，识别后帧龄
约 0.222–0.239 秒；三组均为部分匹配、原生目标四角不完整。机械臂的名义目标、
实测位置和保持参考 8724 未变，未申请租约或发送机器人控制请求。

连续观察尚未通过：后续三相机只读观察器在首帧被损坏格数量条件拒绝。保留原条件
另采 100 张固定相机原图，90 张通过、10 张拒绝；全部仍有 33 个可靠数据位、唯一
ID14 和 9 位候选间距。拒绝帧的异常格从 8 个增至 9 个，新增外边框 `[9,9]`，
区域仍在同一 4×4 角部。已查看通过／失败原图与整流对照，异常位于工具 PCB 的
遮挡边界；没有删除失败帧或放宽策略。因此三组即时检查成功不等于连续运动观察
已具备可用性，下一步需以独立连续图像验证遮挡策略，不能直接沿用通过子集。
