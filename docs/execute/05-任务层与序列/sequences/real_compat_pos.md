# real_compat_pos

## 用途
real-compat 纯位置验收。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=real_compat_pos headless:=true show_rviz:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_real_compat.xml controller_overlay:=$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_real_compat.yaml
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `real_mode` | true |
| `task_dim` | 5 |
| `allow_constrained_traj` | true |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `joint_move` | ready |
| 2 | `pos_move` | below_ready_5cm |
| 3 | `idel` | 无 |

## 判据

- 通过：退出码 0；位置残差 ≤ 1e-3 m。
- 失败信号：误加 orientation 变成工具轴验收。

[返回 05 索引](../README.md)。
