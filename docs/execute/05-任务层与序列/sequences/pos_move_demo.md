# pos_move_demo

## 用途
pos_move 从 ready 向下 5 cm。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pos_move_demo
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| 无额外覆盖 | — |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready |
| 3 | `pos_move` | to: below_ready_5cm |
| 4 | `idel` | 无 |

## 判据

- 通过：退出码 0；位置残余 < 1e-3 m。
- 失败信号：换模型后 below_ready_5cm 未重测。

[返回 05 索引](../README.md)。
