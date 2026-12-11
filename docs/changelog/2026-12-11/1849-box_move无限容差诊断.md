# box_move 临时无限容差诊断

日期：2026-12-11 18:49
类型：临时配置变更 / 行为变化 / 验证

## 目的

观察 `handover_collision_pose` 在当前几何下 IK 究竟停在什么位姿，并让
`box_move` 执行到该停滞点，而不是在预检处直接拒绝、臂完全不动。

## 变化

六轴链路临时放宽，四轴不动：

- `kDefaultBoxTolerance`：0.05 m → 10.0 m
- `kMaxPositionPassTolerance`：0.5 m → 10.0 m
- `6dof.yaml` 的 `pos_move_axis_tolerance_deg`：5.0° → 180.0°
- `tasks.yaml` 的 `position_move.axis_tolerance_deg`：5.0° → 180.0°

10 m 与 180° 是工程意义上的无限大；不使用 `inf`，因为控制器把非有限值
退回 0，反而会收紧通过容差。IK 收敛判据仍是 1 mm / 1°，工具轴能精确对齐
的目标仍会精确对齐。

## 验证

```bash
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=true show_rviz:=false record_bag:=false \
  urdf_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/robotic_arm_sim_wide.urdf \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_wide.xml

ros2 launch view view_sim.launch.py detector:=usb_stereo display:=false \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_wide.xml

ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true -p tool_axis:=plus_z \
  -p task_sequence:=handover_collision_pose -p exit_when_idle:=true
```

结果：任务退出码 0，`sequence 'handover_collision_pose' finished`。

- 目标面 `[0.327 0.205 0.525]`，link6 目标 `[0.288 0.205 0.525]`；
  起点 `[0.070 0.039 0.565]`，工具轴需转 163.53°。
- 预检来自 ready 位形单 seed：`nearest reachable pose is 0.3518 m away`、
  `tool-axis 106.499 deg`，控制器按通过容差接受。
- 实际执行后：`position error 0.0158 m`、`tool-axis error 2.45 deg`。
- 最终 `/joint_states`：`[-2.5411, 1.6641, 1.6254, -1.5837, 0.5419]`，
  依赖 `robotic_arm_sim_wide.urdf` 的放宽限位。

## 关键发现

预检的“不可达”是**单 seed 局部停滞**，不是目标全局不可达：从 ready 实测
关节一次求解停在 0.3518 m / 106.5°，而运行时沿 4 s 轨迹逐拍热启动，最终
只差 0.0158 m / 2.45°。这个终态本来就在原始 5 cm / 5° 容差内。

因此当前预检策略会把这个目标误判为不可达并拒绝下发；是否改为多初值或
沿轨迹热启动预检，需要单独评估，不在本次临时诊断范围内。

## 回退

上述四个值恢复为 0.05 m、0.5 m、5.0°、5.0°；本次不放宽四轴配置。