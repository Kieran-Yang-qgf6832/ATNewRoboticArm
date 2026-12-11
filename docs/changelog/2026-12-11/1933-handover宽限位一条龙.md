# handover_collision_pose 使用 wide 限位一条龙

日期：2026-12-11 19:33
类型：仿真入口 / 限位隔离 / 验证

## 背景

18:59 的仿真 bag 使用标准 `scene_vision_stereo.xml` + `robotic_arm.urdf`，
joint5 限位 ±0.4。`box_move` 把 joint5 推到 -0.4552 rad 后，MuJoCo 限位约束
使关节状态发散：反馈 effort 在 ±100 N·m 间逐帧翻转，joint5 速度到
1507 rad/s，`/joint_states` 在仿真 28.322 s 停止。这是标准模型 joint5
越限引起的仿真失稳，不是控制器命令力矩跳变（命令 effort 最大单帧变化
0.423 N·m）。

## 变化

- 新增 `launch_pack/launch/handover_collision_sim.launch.py`：
  固定 `arm_type=6dof`、`handover_collision_pose`、
  `robotic_arm_sim_wide.urdf`（joint5 ±0.8）、
  `scene_vision_stereo_wide.xml`（物块不参与碰撞）、`usb_stereo`；
  默认 headless、无 RViz/预览窗口、录 bag、跑完退出。
- `arm_task_sim.launch.py` 与 `arm_task_vision_sim.launch.py` 新增
  `urdf_path` 透传。此前视觉一条龙只传 MJCF，控制器仍用标准 URDF，
  wide 场景与标准限位会不一致。
- 主 `robotic_arm.urdf` / `robotic_arm.xml` 的 joint5 ±0.4 与实机契约不变。

## 验证

```bash
ros2 launch launch_pack handover_collision_sim.launch.py
```

结果：退出码 0，`sequence 'handover_collision_pose' finished`。

- 控制器加载 `scene_vision_stereo_wide.xml`；日志中没有
  `joint5 is outside its model limit`。
- `box_move`：`position error 0.0158 m`、`tool-axis error 2.70 deg`。
- 反馈 effort 不再出现 ±100 N·m 的逐帧饱和翻转；关节状态持续到 bag
  结束（仿真 24.048 s），无时间回跳或状态爆飞。
- bag：`.ros/ros2bags/arm_sim_20261211-193419`。

## 残留

- joint5 实测到 **-0.801 rad**，贴 wide ±0.8 边界。本次没有失稳，但后续
  换目标或改 `tool_offset` 时应留余量（例如把 wide 限位放到 ±0.9）。
- `box_move` 期间 joint1 跟踪滞后约 0.5 rad，`sim_pid_controller` 反馈
  effort 峰值约 -90 N·m 平滑追赶，最终回到 -5 N·m。它变化连续，不是这次
  要修的 joint5 限位跳变；若要消除，应调轨迹速度或 joint1 的仿真 PID。

## 回退

删除专用 launch 与两处 `urdf_path` 透传即可；wide 资产与主模型均未改数值。