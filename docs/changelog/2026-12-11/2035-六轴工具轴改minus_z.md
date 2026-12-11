# 六轴工具轴改为 minus_z

日期：2026-12-11 20:35
类型：配置变更 / 行为变化 / 路径修正 / 验证

## 变化

- `6dof.yaml` 的 `tool_axis`：`plus_z` → **`minus_z`**；4dof 不变。
- 修复 `build_tool_axis_target()` 的通用分支：不再把目标面 +Z 硬编码成
  局部 +z，六种工具轴都能正确构造目标姿态。
- `box_move` 带工具轴约束时下发 6 段 SLERP 短弧路点（7 点），避开
  旋转向量在 ±π 附近的分量插值。
- `handover_collision_pose` 新增 `handover_minus_z_pregrasp` 关节点和
  `joint_move` 粗定位，最后约 18 mm 由 `box_move` 修正。
- `ik_solve` 新增 `--tool-axis`，便于离线复现任意轴目标。

## 验证

```bash
ros2 launch launch_pack handover_collision_sim.launch.py
```

退出码 0：`position error 0.0023 m`、`tool-axis error 0.38 deg`；
bag `arm_sim_20261211-203338` 中 joint5 最大 0.728 rad，反馈 effort
无 ±100 N·m 饱和翻转。

## 影响与迁移

- 六轴所有 `box_move` 现在按 minus_z 解释工具轴；旧的 plus_z 粗定位点
  与残差基线需要重测。
- `handover_collision_pose` 只在 wide 仿真（joint5 ±0.8）成立；实机
  joint5 ±0.4 仍不可达。
- 设计与取舍见
  [ADR 2026-12-11/2035](../../adr/2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)。