# 双臂融合第一阶段：臂型 profile 与映射驱动参数化

- 时间：2026-11-30 19:55
- 分支：`feat/unified-arm-profiles`（基于 `refactor/project-architecture` 的 `2969db4`）

## 改了什么

按双臂融合方案完成第一阶段“六轴零行为变化”改造：新增 `arm_type` launch 参数（默认 `6dof`）与 `launch_pack/config/arms/6dof.yaml`；新增可安装的 `launch_pack.arm_profile` Python 模块，把 profile 展开成控制器参数，控制器不再读裸 `task_dim`，改为由 `task_mapping` 绑定 `TaskMapping` 并取 `mapping.task_dim()`；末端 frame 从 `robot_msgs` 跨包常量改为 profile 参数；real/real-compat 配置的 `task_dim: 5` 改为 `task_mapping: tool_axis_5d`。

## 影响谁

- 旧 launch 命令不变，默认仍是六轴、完整 6 维任务；
- `arm_controller` 参数契约：`task_dim` 被 `task_mapping` 取代，新增 `end_effector_frame`；两个参数均为构造期读取，运行中拒绝修改；
- `CartTrajCmd` 消息未改字段，`position[].pos` 的语义改为“由当前 `TaskMapping` 决定长度”；
- 四轴 profile 尚未加入，本阶段传 `arm_type:=4dof` 会因找不到 profile 而失败，属预期的分阶段状态。

## 怎么确认

构建 `robot_msgs arm_controller tasks launch_pack` 通过；`docs/tools/check_quality.sh`：文档检查 OK，两个数值自检 2/2 通过；`ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=reset_then_joint headless:=true show_rviz:=false record_bag:=false exit_when_idle:=true`：日志显示 `task_mapping=full_6dof, task_dim=6`，`joint trajectory finished, max joint error 0.0000 rad`，退出码 0。
