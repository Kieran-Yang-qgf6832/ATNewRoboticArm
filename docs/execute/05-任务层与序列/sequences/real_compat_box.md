# real_compat_box

## 用途
real-compat 视觉抓块验收。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py task_sequence:=real_compat_box headless:=true show_rviz:=false vision_display:=false target_face_mode:=frontal mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_raised_real_compat.xml controller_overlay:=$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_real_compat.yaml
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `target_face_mode` | frontal |
| `real_mode` | true |
| `task_dim` | 5 |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `joint_move` | box_pregrasp_5dof_high |
| 2 | `box_move` | duration 4.0 |
| 3 | `idel` | 无 |

## 判据

- 通过：退出码 0；位置残差 0.0021 m、工具轴 0.34°。
- 失败信号：漏 target_face_mode:=frontal。

[返回 05 索引](../README.md)。
