# box_move_demo

## 用途
四轴 35cm 红箱视觉抓块闭环。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `target_face_mode` | top |
| `mujoco_model` | model_4dof/scene_vision.xml |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | above_box_way |
| 3 | `joint_move` | above_box |
| 4 | `box_move` | tolerance 0.06, offset [0,0,-0.05] |
| 5 | `tool` | suck |
| 6 | `wait` | 0.5 |
| 7 | `joint_move` | above_box_end |
| 8 | `tool` | release |
| 9 | `wait` | 0.2 |
| 10 | `idel` | 无 |

## 判据

- 通过：TargetFace valid/dual/POS_BOX_TOP；位置残差 ≤ 6 cm。
- 失败信号：目标无效或时间戳过期。

[返回 05 索引](../README.md)。
