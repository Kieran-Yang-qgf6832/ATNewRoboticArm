# ready_then_cart

## 用途
先到 ready 再做笛卡尔平移。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=ready_then_cart
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=ready_then_cart
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `cart_move.offset` | 六轴 [0.05,0,0] / 四轴 [0.15,0,0] |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready |
| 3 | `cart_move` | 见参数 |
| 4 | `idel` | 无 |

## 判据

- 通过：退出码 0；四轴位置残余约 0.0003 m。
- 失败信号：从零位形直接 cart_move 会在下发前拒绝。

[返回 05 索引](../README.md)。
