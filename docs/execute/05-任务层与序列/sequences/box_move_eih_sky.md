# box_move_eih_sky

## 用途
四轴眼在手上（eye-in-hand）天块的视觉移动闭环：只验证视觉目标能被任务层消费并
移动到驻点，不吸附、不搬起。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false \
  vision_display:=false record_bag:=false exit_when_idle:=true \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_eye_in_hand_skyblock.xml \
  tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml \
  detector:=r1_block target_kind:=sky_block task_sequence:=box_move_eih_sky
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `detector` | r1_block |
| `target_kind` | sky_block |
| `mujoco_model` | `model_4dof/scene_vision_eye_in_hand_skyblock.xml` |
| `task_sequence` | box_move_eih_sky |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | `eih_see_box` |
| 3 | `box_move` | tolerance 0.06，无 offset |
| 4 | `idel` | 无 |

## 判据

- `TargetFace`：valid=true、has_box=true、mode=dual/triple、
  position_source=POS_BOX_TOP；
- `box_move`：面心约 `[-0.752, 0, 0.200]`，位置误差 ≤ 0.06 m；
- 序列 4 步无 failed。

## 失败信号

- 检测器仍是默认 `red_quad`：`no valid target`；
- 场景相机看不到顶面：`no-target`；
- r1 单帧周期导致 stamp 超过 `box_move.max_age`。

[返回 05 索引](../README.md)。