# 05 任务层与序列

> 运行指南：步骤类型按 YAML 字段查，序列按启动命令查。设计原因见 ADR。
> 任务定义现在是一任务一文件：六轴 `src/tasks/tasks/6dof/<task>.yaml`，四轴
> `src/tasks/tasks/4dof/<task>.yaml`；`config/tasks.yaml` / `config/tasks_4dof.yaml`
> 只是臂型入口（`global_config` + `task_dir`），`tasks_config` 参数仍然指向入口文件。
> 代码结构与新增步骤流程见 [08-开发约定](../08-开发约定.md) 的「任务层组件」。

## 通用字段：payload

所有 step 都可以写可选的 `payload`（质量、长方体尺寸、link6→质心偏移、yaw），
`tool.suck` 成功后锁定、`tool.release` 成功后清零；未写的 step 继承当前负载，
写了则覆盖。命名负载库在 `config/<arm>/payloads.yaml`，`handover_select` 用
`payloads: {big: big, sky: sky}` 按 1/2 选择。完整字段、控制器参数与验收方法见
[13-负载配置与动力学补偿](../13-负载配置与动力学补偿.md)。

## 循环与收尾

任务文件可选 `loop`（`until_flag` + 可选 `on_error`）。`loop` 存在时 `steps` 是循环体；
`until_flag` 在每一步后检查，置位后停止循环。可选 `post_steps` 只在循环正常结束
（`kStopped`）或非循环任务成功后执行，用来做 `vision stop`、`idel`、`reset` 等收尾，
不要把这些步骤放进循环体，否则每轮都会执行。

## 手动启动

[manual_run](manual_run.md)：先用 `ros2 launch` 起控制/视觉链路，再用 `ros2 run tasks task_runner`
单独启动任务层；含六轴/四轴、仿真/实机的完整命令与常用序列清单。

## 步骤类型参数卡（22 类）

[wait](steps/wait.md) · [idel](steps/idel.md) · [reset](steps/reset.md) · [joint_move](steps/joint_move.md) · [joint_waypoints](steps/joint_waypoints.md) · [joint_console](steps/joint_console.md) · [cart_move](steps/cart_move.md) · [cart_waypoints](steps/cart_waypoints.md) · [pos_move](steps/pos_move.md) · [box_move](steps/box_move.md) · [box_pregrasp](steps/box_pregrasp.md) · [box_look](steps/box_look.md) · [vision](steps/vision.md) · [vision_mode](steps/vision_mode.md) · [stack_pick](steps/stack_pick.md) · [stack_place](steps/stack_place.md) · [handover_select](steps/handover_select.md) · [place_back](steps/place_back.md) · [admittance_move](steps/admittance_move.md) · [tool](steps/tool.md) · [teach](steps/teach.md) · [measure](steps/measure.md)

## 对外序列命令卡

[reset_only](sequences/reset_only.md) · [reset_then_joint](sequences/reset_then_joint.md) · [ready_then_cart](sequences/ready_then_cart.md) · [pick_demo](sequences/pick_demo.md) · [cart_cycle_large](sequences/cart_cycle_large.md) · [pos_move_demo](sequences/pos_move_demo.md) · [pos_move_direct](sequences/pos_move_direct.md) · [pos_axis_demo](sequences/pos_axis_demo.md) · [box_move_demo](sequences/box_move_demo.md) · [box_move_demo_sky](sequences/box_move_demo_sky.md) · [box_move_eih_sky](sequences/box_move_eih_sky.md) · [eih_observe](sequences/eih_observe.md) · [handover_grasp_probe](sequences/handover_grasp_probe.md) · [handover_box_pregrasp](sequences/handover_box_pregrasp.md) · [handover_collision_pose](sequences/handover_collision_pose.md) · [handover_pick_place](sequences/handover_pick_place.md) · [pick_back_place_front](sequences/pick_back_place_front.md) · [admittance_demo](sequences/admittance_demo.md) · [teach_demo](sequences/teach_demo.md) · [joint_console_only](sequences/joint_console_only.md) · [joint_console_ui](sequences/joint_console_ui.md) · [waypoints 家族](sequences/waypoints.md) · [edge-cases](sequences/edge-cases.md)
