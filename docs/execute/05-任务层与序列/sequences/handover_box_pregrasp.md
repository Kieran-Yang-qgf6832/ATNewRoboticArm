# handover_box_pregrasp

## 用途

六轴交接区近侧抓块的自动 pregrasp 验收序列：

1. `reset` → `ready` → `wait`；
2. `box_pregrasp` 读取 `target_face_big`，自动计算箱外 10 cm 的 pregrasp 并调 SolveIK；
3. 关节空间移动到 pregrasp；
4. `box_move` 复用/重读同一目标，走最后一段位置 + 工具轴修正；
5. 回 `idel`。

与 `handover_grasp_probe` 的区别：不再依赖手工静态 pregrasp 关节点，也不要求人工
用 `ik_solve` 重算点；目标不可达时会先在箱外半球搜索替代点。

## 前置

```bash
./build.sh --packages-select robot_msgs arm_controller tasks arm_model launch_pack
```

一条龙会启动 MuJoCo 双目场景、`usb_stereo` 检测、控制器与任务层；需要
`/arm_controller/solve_ik` 与 `/target_face_big` 同时可用。

## 命令

通用视觉一条龙（固定仿真专用 joint5 ±1.2 模型）：

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py \
  arm_type:=6dof \
  task_sequence:=handover_box_pregrasp \
  tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/tasks.yaml \
  urdf_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/robotic_arm_sim_pregrasp.urdf \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_pregrasp.xml \
  controller_overlay:=$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_overlay_none.yaml \
  tool_axis:=minus_z detector:=usb_stereo target_face_mode:=frontal \
  headless:=true show_rviz:=false vision_display:=false \
  exit_when_idle:=true record_bag:=false
```

该组合自动启动 wide 双目场景、视觉检测、控制器与 `handover_box_pregrasp`，
序列结束即退出。默认 headless、不录 bag；需要窗口时把
`headless:=false vision_display:=true`。

> **实机限制**：near-side frontal 目标的 10 cm 外侧点需要 joint5 ≈ 0.997 rad，
> 实机/标准模型（±0.4）与 wide（±0.8）都不可达。本验收使用仿真专用 ±1.2 模型，
> 只验证算法链路，不代表实机可行。详见
> [O45](../../../bugs/2026-12-12/2010-box_pregrasp十厘米外侧点超出实机joint5限位.md)。

手动分段启动时，必须把 URDF 与 MJCF 同时换成 pregrasp 版本：

```bash
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=false show_rviz:=false record_bag:=false \
  urdf_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/robotic_arm_sim_pregrasp.urdf \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_pregrasp.xml

ros2 launch view view_sim.launch.py detector:=usb_stereo \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_pregrasp.xml

ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true -p tool_axis:=minus_z \
  -p task_sequence:=handover_box_pregrasp -p exit_when_idle:=true
```

## 预期现象

- `box_pregrasp` 打印目标帧、目标年龄、box goal、箱外法线、distance/search 参数；
- 首选点可解时 `selected preferred (+0.000 m), ... 1 IK attempt(s)`；
  否则打印回退方向与距离、尝试次数；
- 随后 `box_pregrasp: reached pregrasp, ready for box_move`；
- `box_move` 在 `max_age` 内直接复用快照；过期则重读并检查漂移 ≤ 1 cm；
- 最终 `sequence 'handover_box_pregrasp' finished`，退出码 0。

任一阶段失败时序列退出码 1，日志前缀会指出是目标获取、IK 搜索、关节运动还是
box_move 阶段；任务层统一回退 idel。
## 已验证结果

2026-12-12 在六轴 wide 双目场景实测：

```text
box_pregrasp: frame 'target_face_big', target age 0.428 s, box goal [0.288 0.205 0.525] ...
box_pregrasp: IK hit at preferred +0.000 m from preferred; IK converged residual=0.000347 ...
box_pregrasp: selected preferred (+0.000 m), target [0.188 0.204 0.525], 1 IK attempt(s)
joint trajectory finished, max joint error 0.0186 rad
box_pregrasp: reached pregrasp, ready for box_move
box_move finished, position error 0.0107 m
box_move finished, tool-axis error 2.38 deg ...
sequence 'handover_box_pregrasp' finished
```

检查视觉前置可单独执行：

```bash
ros2 topic echo /target_face_big --once   # 需 valid: true、has_box: true、issues: []
```