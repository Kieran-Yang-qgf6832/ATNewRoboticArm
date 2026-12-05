# O38 r1 单帧约 2s，TargetFace stamp 超过 box_move 的 0.5s 新鲜度

- 发现：2026-12-05 20:10
- 状态：已处理（检测提速 + `max_age` 放宽到 1.5s，闭环验证通过）
- 影响：目标已 `valid=true`，但任务层仍报
  `TargetFace stamp age 1.064 s exceeds max_age 0.500 s`，box_move 失败
- 相关：[ADR r1 视觉接入](../../adr/2026-12-05/2021-r1视觉接入与眼在手上TF.md)

## 现象

r1 开始发布有效目标后，`box_move` 仍拒绝：

```
box_move: no valid target ... (last state: TargetFace stamp age 1.064 s
exceeds max_age 0.500 s (check use_sim_time))
```

## 分析

r1 的 pipeline（DBSCAN + RANSAC 分面 + 全分辨率测量）在 640×480、数万候选点上
单帧约 2s；TargetFace 与 TF 的 stamp 是图像时间戳，因此发布时已经比仿真当前时间
旧约 1s。任务层 `box_move.max_age=0.5s` 是按 30Hz 检测器设的，两者不匹配。

## 修复

- 检测提速：`cluster.voxel_m` 0.006→0.012、`plane.ransac_iterations` 300→100、
  `ransac_sample_cap` 2500→1000；
- `tasks_4dof.yaml` 的 `box_move.max_age` 0.5→1.5s，容纳 r1 的检测周期。
  箱体在等待窗口内静止，目标不会漂。

## 验证

`box_move_eih_sky` 成功：日志 `target age 0.974 s`，取到面心
`[-0.752,0,0.200]`，位置误差 4.11cm（容差 6cm），序列正常结束。

## 注意

`max_age=1.5s` 是按 r1 当前速度放宽的；若后续继续提速，应同步收回，避免视觉节点
卡住时长时间使用旧目标。