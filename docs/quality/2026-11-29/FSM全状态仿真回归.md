# FSM 全状态仿真回归验证

- 时间：2026-11-29
- 分支：`refactor/project-architecture`
- 目的：验证 9 个注册 FSM 状态在重构后的仿真结果是否与重构前基线一致。
- 基线来源：仓库中重构前已记录的 execute/bugs/changelog/quality 文档判据；没有对所有状态做同机重构前重跑。
- 通用命令：`ROS_DOMAIN_ID=<独立值> ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=<SEQ> headless:=true show_rviz:=false record_bag:=false exit_when_idle:=true`

## 结果总表

| FSM 状态 | 验证入口 | 重构前基线 | 本次结果 | 判定 |
|---|---|---|---|---|
| `idel` | `reset_only` | 退出码 0；`idel: hold engaged` | 退出码 0；`idel: hold engaged (safe_reentry=no, ff_gain=1.000, real_mode=no)` | 一致 |
| `reset` | `reset_only` / `reset_then_joint` | 无 `reset did not reach the target`；复位后回 `idel` | 无复位失败日志；`exp_state -> reset` 后正常进入 `idel` | 一致 |
| `joint_traj` | `reset_then_joint` | 最大关节误差约 0.0000 rad；退出码 0 | `joint trajectory finished, max joint error 0.0000 rad`；退出码 0 | 一致 |
| `cart_traj` | `ready_then_cart` | 末端误差 0.0003–0.0007 m；退出码 0 | `cart_traj finished, position error 0.0007 m`；退出码 0 | 一致 |
| `cart_traj` | `pos_move_demo` | 位置误差 0.0009 m、姿态漂移 14.42°（旧记录） | 位置误差 0.0037 m、姿态漂移 8.04° WARN，均通过；退出码 0 | 结果类别一致；数值在合理波动内 |
| `cart_traj` | `unreachable_near` | 预期失败；下发前拒绝，task_runner 退出码 1 | `Cartesian trajectory REJECTED before any motion ... UNREACHABLE`；task_runner 退出码 1 | 一致 |
| `servo` | `servo_track_demo.launch.py`，20 s | 源内判据：mean ≤10 mm、peak ≤20 mm | `mean=0.82 mm peak=4.00 mm tf_failures=0`；`acceptance passed` | 一致 |
| `admittance` | 参数服务切入 `exp_state:=admittance` | 能进入并保持；退出清理 `trajectory_active_` | `current_state=admittance`，切回 `idel` 成功；无 ERROR | 进入/退出一致；轨迹响应未覆盖 |
| `teach_pendant` | 参数服务切入 `exp_state:=teach_pendant` | 只能从 `idel` 进入且只能回 `idel` | `current_state=teach_pendant`，切回 `idel` 成功；无 ERROR | 状态迁移一致；外力拖动语义未覆盖 |
| `measure` | `arm_measure_sim.launch.py`，`trajectory_seed:=1/20261013` | `激励轨迹就绪 ... 最终违例 0`；生成约 50 s，CSV 输出 | 两次运行均未出现 `激励轨迹就绪`，状态停留在 `measure` 直到 step_timeout；未生成 CSV | **未通过验证 / 不可判定** |
| `inertial_hold` | `inertial_hold_sim.launch.py` + `evaluate_inertial_hold.py` | RMS 0.42 mm / 峰值 0.70 mm；姿态 RMS 0.18° / 峰值 0.36°，PASS | RMS 0.4350 mm / 峰值 0.7923 mm；姿态 RMS 0.1777° / 峰值 0.3643°，PASS | 一致 |

## 关键证据

- `reset_only`：退出码 0，`idel: hold engaged`，`sequence 'reset_only' finished`。
- `reset_then_joint`：`joint trajectory finished, max joint error 0.0000 rad`，退出码 0。
- `ready_then_cart`：`cart_traj finished, position error 0.0007 m`，退出码 0。
- `pos_move_demo`：`pos_move finished, position error 0.0037 m`，`orientation drift 8.04 deg (warn threshold 10.00 deg)`，退出码 0。
- `unreachable_near`：控制器下发前拒绝；`task_runner` 退出码 1，机械臂切回 `idel`。
- `servo_track_demo`：`tracking finished: samples=1001 mean=0.82 mm peak=4.00 mm tf_failures=0`，`acceptance passed`。
- `admittance` / `teach_pendant`：`ros2 param get /arm_controller current_state` 分别为 `admittance`、`teach_pendant`，再切回 `idel` 均成功。
- `inertial_hold`：评估脚本 `verdict: PASS`，`base_state valid 100.0%`，`ik converged 100.0%`。
- `measure`：日志只有 `measure active for 20.00 s`，没有 `激励轨迹就绪`；最终 `measure did not reach 'idel' within ... s (current state: measure)`。

## `measure` 未通过的原因分析

- 重构前后 `ParamterMeasureState` 实现逐行对比：除拆分产生的文件头/构造初始化列表外，函数体一致；`ExcitationTrajectory` 的生成逻辑未改动。
- `arm_measure_sim.launch.py` 仍通过带节点键的 override 文件传入 `urdf_path`、`measure_trajectory_seed`、`measure_trajectory_period` 等参数；控制器参数行可见该 override 文件。
- 两次运行分别使用 `trajectory_seed=20261013` 与 `trajectory_seed=1`、`trajectory_period=5.0`、`step_timeout=300.0`，均未进入 `激励轨迹就绪`。
- 尝试在独立 worktree 构建重构前基线做同机对照，但基线 workspace 缺少已初始化的第三方子模块与 `view`/`mujoco_3d_lidar` 安装产物，未能完成对照运行。
- 因此本项**不能判定为重构引入的回归，也不能判定为与重构前一致**；需要单独排查激励轨迹生成线程/环境耗时或参数传递。

## 其他限制

- `admittance`、`teach_pendant` 只验证了状态进入/退出与保持，未覆盖外部力扰动、轨迹响应与人工拖动语义。
- `joint_console` 不是 FSM 状态；其底层 `joint_traj` 已覆盖，但终端/Qt 交互语义未覆盖。
- `box_move` 视觉链路未纳入本次全状态验证；`cart_traj` 已由 `ready_then_cart`、`pos_move_demo` 和失败反例覆盖。
- 所有序列结束时的 `controller_manager.pal_statistics: context cannot be slept with because it's invalid` 是 launch 关停 ROS 上下文时的收尾日志，不影响判定。

## 结论

除 `measure` 外，9 个 FSM 状态中的 8 个在自动化仿真覆盖范围内与重构前基线一致：正常路径退出码、状态切换、关键误差数值与预期失败路径均符合记录。`measure` 状态未达到基线判据，且未完成同机重构前对照，报告为“未通过验证 / 待单独排查”，不作为本次重构成功的证据。
