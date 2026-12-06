# 顶视标记遮挡时的图像身份证据

本站 `calibration.marker_identity` 提供显式的图像证据策略
`april36h11_partial_cells_v1`。它适用于当前 AprilTag 36h11、两层黑边的网格板，
调用视觉子模块完成区域投影和全字典比较；本站只规定参考绑定与质量条件。
这不是新的运动入口，现有 `marker_contact` 尚未调用它。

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
参数或运动。运行时接入仍需同一任务的相机来源、原图时效、冻结目标、标定／TCP、
控制权、互锁及停止恢复语义；这些条件尚未由此模块实现或验收。

本轮实际复核：先以 source316 的完整 ID14 图像创建参考，再评估 source317／319
六张历史原图和 source321 三张新只读原图。九张均为 33 个可靠数据位、唯一 ID14、
9 位间距，完整解码失败保留。新图有 56 个公共板角点，最大位移约 0.14–0.21 px。
这证明有限原图用例通过本策略，不证明机器人已到位、停止性能合格或吸盘已触碰中心。
