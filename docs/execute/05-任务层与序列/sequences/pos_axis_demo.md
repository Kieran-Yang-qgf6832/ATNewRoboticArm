# pos_axis_demo

## 用途
pos_move 的 orientation 工具轴演示。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=pos_axis_demo
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `orientation` | 四轴 [0,0,-0.333487092,0.942754666] |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready |
| 3 | `pos_move` | 向下带 orientation |
| 4 | `pos_move` | 回 ready_pos |
| 5 | `idel` | 无 |

## 判据

- 通过：退出码 0；四轴向下轴误差约 0.06°。
- 失败信号：四轴姿态四元数映射写错。

[返回 05 索引](../README.md)。
