# cart_cycle_large

## 用途
四轴连续四段 15 cm 笛卡尔循环。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=cart_cycle_large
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
| 3 | `cart_move` | [0.15,0,0] |
| 4 | `cart_move` | [0,0,-0.15] |
| 5 | `cart_move` | [0,0,0.15] |
| 6 | `cart_move` | [-0.15,0,0] |
| 7 | `idel` | 无 |

## 判据

- 通过：退出码 0；最后一段残余 0.0002 m。
- 失败信号：单段工具指向漂约 12°，不要再加行程。

[返回 05 索引](../README.md)。
