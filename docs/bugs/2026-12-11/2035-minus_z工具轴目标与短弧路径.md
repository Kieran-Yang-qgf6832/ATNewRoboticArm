# minus_z 工具轴目标姿态与短弧路径

- 日期：2026-12-11 20:35
- 严重度：高（工具轴反 177°；关节越限；仿真 QACC 发散）
- 状态：已修（wide 仿真验收通过；实机装配与 joint5 行程待确认）
- 相关：[ADR 2026-12-11/2035](../../adr/2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)、
  [变更 2026-12-11/2035](../../changelog/2026-12-11/2035-六轴工具轴改minus_z.md)、
  [ADR 2026-12-10/1820](../../adr/2026-12-10/1820-box_move按tool_axis通用对齐面Z.md)

## 现象

1. `6dof.yaml` 改为 `tool_axis: minus_z` 后，`box_move` 日志的目标轴仍是
   面 +Z，但执行完 `tool-axis error 177.33 deg`；工具尖端偏离目标 78 mm。
2. 修正目标姿态构造后，`box_move` 沿两点轨迹运行时 joint3/4 越限
   （约 2.87/2.88 rad），位置差 0.55 m。
3. 把目标换成“最接近起点”的等价旋转向量后，joint5 又到 -0.973 rad，
   随后 MuJoCo `QACC unstable`，反馈 effort 出现 ±100 N·m 翻转。
4. 加 SLERP 路点但不加 pregrasp 时，仍会在 joint5 -0.8704 处触发
   QACC unstable。

## 根因

1. **目标姿态构造硬编码局部 +z**：`build_tool_axis_target()` 的通用分支
   把目标面 +Z 直接作为目标旋转矩阵的第三列。`tool_axis=minus_z` 时实际
   构造的是 +z 对齐，验收用 -z 就得到 180° 误差。
2. **控制器按旋转向量分量插值**：`Trajectory` 对 6 维位姿做五次插值。
   起点和目标都在 ±π 附近但轴向相反时，两点插值会经过接近单位姿态的
   奇异路径，把 joint3/4/5 顶出限位。
3. **IK 分支**：即使目标可达，从 ready 直接走长距离 `box_move` 会落到
   另一个 wrist 分支；需要先到目标附近的可行 pregrasp。

## 修复

- `build_tool_axis_target()` 用局部工具轴 + 垂直参考轴两张基构造目标姿态，
  六种轴通用；不再假设局部 +z。
- `box_move` 带工具轴约束时按 SLERP 生成 6 段短弧路点（7 点），逐点选择
  靠近前一点的旋转向量等价表示；其他步骤保持两点。
- `handover_collision_pose` 新增 `handover_minus_z_pregrasp`（目标前约
  18 mm）并在 `box_move` 前 `joint_move` 到该点。
- `ik_solve` 增加 `--tool-axis`，可离线复现任意轴目标。

## 验证

```bash
ros2 launch launch_pack handover_collision_sim.launch.py
```

- 退出码 0；`position error 0.0023 m`、`tool-axis error 0.38 deg`。
- bag `arm_sim_20261211-203338`：joint5 范围 `-0.229..+0.728`，反馈
  effort 无 ±100 N·m 饱和；最大单帧变化 7.8 N·m（reset 起步）。
- 离线 `ik_solve --tool-axis minus_z`：从 ready 到目标 7 次迭代收敛，
  位置 2e-6 m、轴 0.0000°；从 pregrasp 到目标 4 次迭代收敛。

## 残留

- 实机 joint5 ±0.4 仍无法到达该侧抓目标（pregrasp 0.728 rad、目标
  0.682 rad）；本修复只适用于 wide 仿真。
- 其他六轴 `box_move` 序列的旧 plus_z 粗定位点与残差基线需要重测。
- `joint_move` 到 pregrasp 的残差约 0.0137 rad，略高于 0.01 告警阈值。