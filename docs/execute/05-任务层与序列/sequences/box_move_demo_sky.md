# box_move_demo_sky

## 用途
四轴 20cm 红蓝天块视觉抓块闭环。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false vision_display:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml target_kind:=sky_block task_sequence:=box_move_demo_sky
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `target_kind` | sky_block |
| `task_sequence` | box_move_demo_sky |
| `target_face_mode` | top |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | above_box_way |
| 3 | `joint_move` | above_box_sky |
| 4 | `box_move` | tolerance 0.06, offset [0,0,-0.05] |
| 5 | `tool` | suck |
| 6 | `wait` | 0.5 |
| 7 | `joint_move` | above_box_end |
| 8 | `tool` | release |
| 9 | `wait` | 0.2 |
| 10 | `idel` | 无 |

## 判据

- 通过：valid=true / DUAL / POS_BOX_TOP / box=0.2m；10 步无 sequence failed。
- 失败信号：只切场景未切 target_kind 或序列。

[返回 05 索引](../README.md)。
