# reset_then_joint

## 用途
复位后关节运动到 ready。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=reset_then_joint
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=reset_then_joint
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| 无额外覆盖 | — |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready, duration: 3.0 |
| 3 | `idel` | 无 |

## 判据

- 通过：退出码 0；关节误差 < 0.01 rad。
- 失败信号：四轴漏传 arm_type:=4dof。

[返回 05 索引](../README.md)。
