# pos_move_direct

## 用途
pos_move 直接给基座系坐标。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=pos_move_direct
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `position` | [-0.317929,0.014646,0.554317] |
| `max_drift_deg` | 15.0 |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready |
| 3 | `pos_move` | 见参数 |
| 4 | `idel` | 无 |

## 判据

- 通过：退出码 0；位置到位。
- 失败信号：换 URDF 后坐标未重算。

[返回 05 索引](../README.md)。
