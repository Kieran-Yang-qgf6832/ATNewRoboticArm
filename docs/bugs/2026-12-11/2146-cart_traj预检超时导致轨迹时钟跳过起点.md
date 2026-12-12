# cart_traj 预检超时使轨迹时钟跳过起点，box_move 在 joint5 限位处力矩饱和

- 日期：2026-12-11 21:46
- 严重度：高（反馈 effort ±100 N·m 饱和翻转；joint5 超出模型限位；跟踪偏差 2.754 rad）
- 状态：已定位（未修；待修复后复测）
- 相关：[O43 minus_z 工具轴目标姿态与短弧路径](2035-minus_z工具轴目标与短弧路径.md)、
  [F6 IK 空转 200 次迭代拖垮实时控制回路](../2026-10-08/2127-IK空转拖垮实时回路.md)、
  [O19 每段轨迹首末跳动](../2026-11-15/0913-轨迹段边界跳动.md)、
  [ADR 2026-12-11/2035 六轴工具轴改 minus_z 与 box_move 短弧路径](../../adr/2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)

## 现象

最近一次仿真 bag `.ros/ros2bags/arm_sim_20261211-212521`
（2026-12-11 21:25:21，序列 `handover_collision_pose`，
`box_move` frame `target_face_big`、offset `[-0.05, 0, 0]`）：

1. `/joint_states.effort` 在 19.05–20.05 s 剧烈跳变：
   - joint1 `0 → +100 N·m`；
   - joint2 `-44 → +100 → -100 N·m`，单帧变化 200 N·m；
   - joint3 `±100 N·m` 来回翻转；
   - joint4 约 `-30.2…+45.0 N·m`，joint5 约 `-7.4…+23.8 N·m`。
2. 同一时段反馈速度：joint2 `30.8 rad/s`、joint3 `59.4 rad/s`、
   joint4 `127.4 rad/s`、joint5 `57.8 rad/s`，已经进入数值失稳。
3. `/arm_controller/joint_command.position` 在 header 18.122 s 仍是 ready
   `[0, 1.2, 2, -1, 0]`；header 18.680 s 直接变为
   `[0.849, 1.067, 2.084, -0.762, 0.810]`。单帧 joint1 跳 `+0.849 rad`
   （约 48.6°），joint5 跳 `+0.810 rad`。joint5 的 `0.810` 正好是
   `upper_limit 0.8 + joint_limit_slack 0.01`，说明逆解顶在 joint5 上限。
4. 两个控制命令周期之间间隔 **0.558 s**；随后 `cart_traj` 的周期约为
   0.16–0.19 s，还有一个 0.34 s 的周期。控制器配置是 500 Hz，
   但这段实际只有约 5–6 Hz。
5. 控制器日志：
   - `target accepted with the relaxed position pass tolerance: nearest reachable pose is 0.0020 m away (converge 1.0e-03 m, pass 1.0e+01 m)`；
   - `joint5 is outside its model limit (0.8962 rad)`；
   - `cart_traj: trajectory finished with 2.754 rad tracking deviation at joint3`。
6. 任务日志：`box_move finished, position error 0.9128 m`、
   `tool-axis error 64.02 deg`；但序列仍继续并最终显示 `finished`。

## 根因

1. **`handover_collision_pose` 没有先到 pregrasp**

   `src/tasks/config/tasks.yaml:557` 的
   `joint_move handover_minus_z_pregrasp` 被注释掉，`box_move` 从 ready
   直接执行到 `target_face_big`。O43 已明确记录：从 ready 直接走长距离
   `box_move` 会落到另一个 wrist 分支；修复方案要求先在 joint 空间到
   `handover_minus_z_pregrasp`。本次运行正是缺少这一步的回归。

2. **`cart_traj` 预检与 IK 在实时控制回路内超时**

   `CartTrajState::run()` 在下发前调用 `check_target_reachable()`
   （`src/arm_controller/arm/cart_traj_state.cpp:641`）。该函数对终点和
   中间采样点各做一次完整 IK，本次 7 点轨迹的预检 + IK 使一个控制周期
   实际拉长到约 0.56 s。`update()` 是 500 Hz（周期 2 ms）实时回路，
   这已经构成严重 overrun。

3. **轨迹时钟使用了旧的时间戳，第一拍跳到了约 28% 行程**

   `begin_motion()` 用当前控制周期的起始时间调用
   `traj.start(time)`（`src/arm_controller/arm/cart_traj_state.cpp:1029`、
   `:1041`），而这一拍被预检阻塞了约 0.56 s。下一拍
   `Trajectory::update()` 计算 `elapsed = time - start_time_point_`
   （`src/arm_controller/lib/calculate/trajectory.cpp:96`），看到已经过去
   0.558 s；轨迹总时长只有 2 s，于是第一条实际执行的轨迹点直接落在
   s ≈ 0.28 处，而不是从起点开始。

4. **提前到达的轨迹点让 5D IK 落到 joint5 限位分支**

   5D `tool_axis=minus_z` 只约束位置和工具轴方向，绕工具轴滚转自由。
   在该提前到达的点上，IK 收敛到 joint5 上限：
   命令 `0.810 rad`，反馈随后到 `0.8962 rad`。这与 O43 记录的现象 3/4
   同源——从 ready 直接 `box_move` 会在 joint5 限位附近跳分支。

5. **SimPid 把位置阶跃放大成力矩饱和**

   `SimPidController` 的控制律为
   `effort = effort_ref + kp * position_error + kd * velocity_error`
   （`src/arm_controller/controller/src/sim_pid_controller.cpp:109`）。
   仿真配置 joint1–3 的 `kp = 200`（`src/arm_controller/config/arms/6dof.yaml:136`）。
   0.849 rad 的位置阶跃乘 200 约为 170 N·m，立即被 MuJoCo 的
   `±100 N·m` 执行器限幅截断。随后关节高速冲过目标，反馈 effort 在
   ±100 N·m 之间翻转。

## 证据补充

- `/arm_controller/joint_command.effort` 全程只有约 ±12.6 N·m（joint2 最大
  单帧变化 4.6 N·m），说明前馈力矩是平滑的；`/joint_states.effort` 的
  ±100 N·m 来自位置误差被 SimPid 放大，不是力矩指令本身。
- 上一次 bag `arm_sim_20261211-212443` 同样复现：第一条变化命令在
  0.52 s 周期缺口后跳到 `[-0.829, 1.271, 2.032, -1.038, -0.810]`，
  joint5 到 `-0.81 rad`，joint4 速度甚至达到 `1280 rad/s`。
- `kDefaultBoxTolerance = 10.0`（`src/tasks/executor/task_executor.cpp:47`）
  和 `position_move.axis_tolerance_deg: 180.0`（`tasks.yaml:95`）是临时诊断
  放宽值，导致 0.9128 m / 64° 的 `box_move` 仍被当作成功。

## 修复建议（未实施）

1. **恢复 pregrasp 步骤**：在 `handover_collision_pose` 的 `box_move` 前
   启用 `joint_move handover_minus_z_pregrasp`，避免从 ready 直接进入
   joint5 限位附近的 wrist 分支。
2. **修正轨迹时钟起点**：预检完成后的第一拍不要用被预检拖长的旧 `time`
   启动轨迹；改为在预检结束后标记 `start_pending`，在下一拍真正执行 IK
   前用当前 `time` 调 `traj.start()`，或把预检移出实时控制周期。
3. **限制实时回路 IK 预算**：位置约束轨迹的预检与执行 IK 设置明确的
   迭代上限，必要时缓存预检结果；500 Hz 周期内不能跑满 200 次迭代。
4. **恢复严格验收**：诊断结束后把 `box_move` 容差恢复到 5 cm、
   工具轴容差恢复到 5°；在任务层增加「首帧命令与上一帧保持命令连续」
   的检查，防止轨迹时钟跳变再次被吞掉。
5. **补充回归验收**：复跑 `handover_collision_pose` 的 wide 仿真，检查
   `joint_command.position` 首帧变化、`/joint_states.effort` 无 ±100 N·m
   饱和、joint5 在 ±0.8 内、跟踪偏差 < 0.05 rad，并保存对应 bag。

## 验证（待修复后补）

待修复后复跑并记录 bag 路径、首帧命令、effort 极值与最终位置/轴误差。