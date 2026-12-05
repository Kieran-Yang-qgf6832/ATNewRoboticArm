# pick_demo

## 用途
末端开关 + 等待 + 笛卡尔下探。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pick_demo
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=pick_demo
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `cart_move.offset` | 六轴 [0,0,-0.05] / 四轴 [0,0,-0.15] |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | to: ready |
| 3 | `tool` | action: suck |
| 4 | `wait` | 1.5 |
| 5 | `cart_move` | 见参数 |
| 6 | `idel` | 无 |

## 判据

- 通过：退出码 0；四轴位置残余约 0.0007 m。
- 失败信号：漏 wait；tool action 与 tool.on/off 不一致。

[返回 05 索引](../README.md)。
