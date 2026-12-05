# reset_only

## 用途
复位后回空闲。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=reset_only
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| 无额外覆盖 | — |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `idel` | 无 |

## 判据

- 通过：退出码 0；日志 reset → idel。
- 失败信号：控制器未就绪或 current_state 未刷新。

[返回 05 索引](../README.md)。
