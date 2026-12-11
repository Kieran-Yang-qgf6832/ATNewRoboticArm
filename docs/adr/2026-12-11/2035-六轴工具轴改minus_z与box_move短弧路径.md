# 六轴工具轴改为 minus_z，box_move 走短弧 + pregrasp

- 状态：已采纳（仿真验收通过；实机装配待现场确认）
- 日期：2026-12-11 20:35
- 相关：[ADR 2026-12-10/1820](../2026-12-10/1820-box_move按tool_axis通用对齐面Z.md)、
  [缺陷 2026-12-10/2220](../../bugs/2026-12-10/2220-六轴工具轴误配minus_z.md)、
  [变更 2026-12-11/2035](../../changelog/2026-12-11/2035-六轴工具轴改minus_z.md)

## 背景

2026-12-10 曾依据 `link6.STL` 的 z 范围 `[0, +0.0390]` 与 `ee_site +0.05`
判定六轴工具端在 link6 **+z**，并把 `minus_z` 记成误配。实际观察相反：
`plus_z` 下末端工具的工作端朝向箱外。也就是说 `link6.STL` 的 +z 是法兰/
腕部本体方向，实际末端执行器装在 link6 **-z** 侧；`tool_offset` 应从 -z
量起。

同时发现两个链路缺陷：

1. `build_tool_axis_target()` 的通用分支把目标轴硬编码成局部 +z 的第
   三列。`tool_axis=minus_z` 时目标姿态实际仍按 +z 构造，验收用 -z
   测到 177° 误差。
2. 控制器 `Trajectory` 对 6 维位姿按旋转向量**分量**做五次插值。
   当起点/目标都在 ±π 附近但轴向相反时，两点插值会经过接近单位姿态的
   奇异路径，把 joint3/4/5 顶出限位；把目标换成等价的“最近表示”也会
   落到另一个 wrist 分支。

## 决策

1. `6dof.yaml` 的 `tool_axis` 改为 **minus_z**；4dof 仍为 `minus_x`。
2. `build_tool_axis_target()` 用局部工具轴 + 垂直参考轴两张基构造目标
   姿态，支持六种轴；不再假设局部 +z。
3. `box_move` 带工具轴约束时，任务层按起终点 **SLERP** 生成 6 段短弧
   路点（共 7 点，控制器上限 8），逐点选择靠近前一点的旋转向量等价
   表示；位置仍为线性插值。其他步骤保持两点轨迹。
4. `handover_collision_pose` 增加关节空间粗定位点
   `handover_minus_z_pregrasp`（目标前约 18 mm，由离线
   `ik_solve --tool-axis minus_z` 求得），在 `box_move` 前先
   `joint_move` 到该点，最后 18 mm 由视觉修正。
5. `ik_solve` 新增 `--tool-axis` 选项，离线可复现任意轴目标。

## 后果

- 六轴所有 `box_move` 现在按 minus_z 解释工具轴；`handover_grasp_probe`
  等基于旧 plus_z 粗定位点的序列需要重新标定，不能沿用旧残差基线。
- `handover_collision_pose` 的 pregrasp 需要 joint5 ≈ 0.728 rad、目标
  解 joint5 ≈ 0.682 rad；标准 URDF/实机的 joint5 ±0.4 仍不可达，本序列
  只在 `robotic_arm_sim_wide.urdf`（joint5 ±0.8）下成立。
- `link6.STL` 的 +z 几何不变；若要让仿真几何与真实工具一致，应另外
  增加 -z 侧工具模型/`ee_site`，本次未改模型文件。
- `handover_minus_z_pregrasp` 是当前 wide 场景/视觉目标的离线解；换布局、
  箱体或相机后必须重算。

## 验证

```bash
ros2 launch launch_pack handover_collision_sim.launch.py
```

- 退出码 0，`sequence 'handover_collision_pose' finished`。
- `joint_move ready` 0 error；`joint_move handover_minus_z_pregrasp`
  残差约 0.0137 rad（略高于 0.01 告警阈值，未判失败）。
- `box_move`：`position error 0.0023 m`、`tool-axis error 0.38 deg`。
- bag `arm_sim_20261211-203338`：joint5 范围 `-0.229..+0.728`，
  反馈 effort 无 ±100 N·m 逐帧翻转；最大单帧变化 7.8 N·m（reset 起步）。
- 失败对照：minus_z 两点大角度 → joint3/4 超限；等价表示两点 →
  joint5 -0.973；均记录在本次试错中，最终由 pregrasp + SLERP 解决。