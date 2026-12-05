# phase-3-real-compat

## 用途
real-compat 三条验收序列入口。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=real_compat_joint headless:=true show_rviz:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_real_compat.xml controller_overlay:=$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_real_compat.yaml
ros2 launch launch_pack arm_task_vision_sim.launch.py task_sequence:=real_compat_box headless:=true show_rviz:=false vision_display:=false target_face_mode:=frontal mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_raised_real_compat.xml controller_overlay:=$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_real_compat.yaml
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `real_mode` | true |
| `task_dim` | 5 |
| `allow_constrained_traj` | true |
| `target_face_mode` | frontal（box） |

## 通过判据

- 三条退出码 0；box 残差 0.0021 m / 轴 0.34°；joint6≈0。

## 失败信号

- 只加 equality 不关 motor6 gear；box 漏 frontal。
