# eih_observe

## 用途
眼在手上观察位姿保持：摆到 `eih_see_box` 后停住，给 `check_sim_vision` 采样用，
不做 box_move。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false \
  vision_display:=false record_bag:=false exit_when_idle:=false \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_eye_in_hand_skyblock.xml \
  tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml \
  detector:=r1_block target_kind:=sky_block task_sequence:=eih_observe
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `detector` | r1_block |
| `task_sequence` | eih_observe |
| `exit_when_idle` | false（保持节点运行，便于采样） |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | `eih_see_box` |
| 3 | `idel` | 无 |

## 判据

- `check_sim_vision -p target_kind:=top_face` 在 20 s 内收满 samples 并 PASS；
- 顶面心 / 法线 / 箱心误差在门限内。

[返回 05 索引](../README.md)。