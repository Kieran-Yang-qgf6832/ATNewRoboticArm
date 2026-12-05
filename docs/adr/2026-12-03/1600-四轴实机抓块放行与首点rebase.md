# ADR-20261203-1600：四轴实机抓块放行与首点 rebase

- 状态：已采纳
- 日期：2026-12-03 16:00
- 相关：`src/launch_pack/config/ros2_controller_real_4dof.yaml`、`src/launch_pack/launch/arm_real.launch.py`、`src/arm_controller/arm/cart_traj_state.cpp`、`src/tasks/config/tasks_4dof.yaml`、[ADR-20261122-1007 重力前馈与起步力矩连续性](../2026-11-22/1007-重力前馈与起步力矩连续性.md)、[O34](../../bugs/2026-12-03/1600-四轴笛卡尔路点六维索引越界.md)

## 背景

四轴实机此前不能跑 `box_move`：

- 共享的 `ros2_controller_real.yaml` 为六轴实机保留 `allow_constrained_traj: false`，
  且最后加载的 `task_mapping: tool_axis_5d` 会覆盖四轴 profile 的 `xz_axis2d`；
- ADR-20261122-1007 记录 `pos_move` / `box_move` 没有首点 rebase：首点取发布时刻实测位姿，
  与锁存命令之差会在第一个控制周期被 IK 吃掉，等效约 3 rad/s 的起步速度脉冲，
  明确要求打开 `allow_constrained_traj` 前完成；
- 实机 MCU 固件没有气泵控制通道，`pack.air_pump` 只能恒发 0，吸盘动作无法在硬件上验证。

本次目标是把四轴实机的抓块**流程**打通到可现场演示：约束轨迹可用、首点安全、
`/tool_cmd` 正常发出，吸附与搬运留待气泵硬件接入。

## 决策

1. **新增四轴实机 overlay** `config/ros2_controller_real_4dof.yaml`，由
   `arm_real.launch.py` 在 `ros2_controller_real.yaml` 之后加载（仅 `arm_type:=4dof`）：
   - `task_mapping: xz_axis2d`，覆盖六轴遗留的 `tool_axis_5d`；
   - `allow_constrained_traj: true`，放行 `pos_move` / `box_move` / `cart_waypoints`；
   - `pos_move_tolerance: 0.05`，与 `ros2_controller_vision_4dof.yaml` 保持一致，
     避开俯视抓块下降段在奇异点附近的 IK 跳分支；
   - 恢复四轴 `default_kp/default_kd`（共享 real yaml 的六轴数组会覆盖 profile 的四轴值）。
2. **六轴实机保持现状**：`allow_constrained_traj=false`、`task_mapping=tool_axis_5d`；
   四轴 overlay 不参与六轴启动。
3. **首点 rebase 用锁存命令位姿**：`CartTrajCmd`（`pos_move` / `box_move`）和
   `WaypointTrajCmd`（`cart_waypoints`）的轨迹首点都改用 `CartTrajState::hold_position_`，
   不再使用发布时刻的实测关节角；保持命令仍只在状态进入/轨迹结束时锁存，符合 F1/C4。
4. **任务层四轴默认值**：`tasks_4dof.yaml` 新增 `executor.tool_axis: minus_x`、
   `executor.box_move_tool_axis: true`；`task_executor` 在命令行/参数文件未显式覆盖时采用
   YAML 值，实机手动启动不必再记 `-p tool_axis:=minus_x`。
5. **吸盘只做软件默认**：不改 MCU 协议，`tool` 步骤照常发布 `/tool_cmd` 且不阻塞任务；
   气泵硬件与固件到位后再实现 `pack.air_pump` 的真实控制。
6. **不新增一键启动**：`arm_real.launch.py` 仍只起控制器层，完整启动顺序写入
   [04 实机首次运行与标定](../../execute/04-实机首次运行与标定/README.md)。

## 备选方案

- **直接修改共享 `ros2_controller_real.yaml`**：四轴值会破坏六轴实机，否决。
- **扩展 profile 的 `real_*` 字段**：架构更统一，但要同时改 profile 解析、两个 profile、
  launch 与 real yaml 四处；本次先用独立的四轴 overlay，后续可再收敛。
- **重新锁存实测位姿**：会改写保持目标，跟踪误差大时可能引入下坠/冲击，否决。
- **只放行 box_move**：需要新增细分开关和额外的拒绝分支；本次保持单一开关语义，
  三类轨迹共用首点 rebase。
- **在任务层做吸盘模拟成功**：任务层本来就不检查执行结果；额外模拟没有收益，否决。

## 后果

- 四轴实机默认可以使用 `pos_move` / `box_move` / `cart_waypoints`；
  六轴实机行为不变。
- 实机首次验证前仍必须完成 Phase 5 关节标定；相机使用占位外参时目标位置有偏差，
  精度需等手眼标定。
- 气泵未接入时 `tool` 只发布 `/tool_cmd`，箱子不会吸附；流程验收以运动到位与命令发布为准。
- 首点 rebase 改变了轨迹起点参考：仿真 `box_move` 的位置误差与历史日志一致
  （0.0377 m），说明没有引入额外回归；实机仍需小步确认。
- 四轴 `cart_waypoints` 原有的 6 维索引越界一并修复，见
  [O34](../../bugs/2026-12-03/1600-四轴笛卡尔路点六维索引越界.md)。