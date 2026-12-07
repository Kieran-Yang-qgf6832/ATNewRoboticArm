# joint_console_only

## 用途
终端交互式关节运动；关节角按弧度逐项输入。

## 命令

```bash
ros2 run tasks task_runner --ros-args -p use_sim_time:=true -p task_sequence:=joint_console_only -p exit_when_idle:=true
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| 无额外覆盖 | — |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `joint_console` | duration 3.0, ui false |
| 2 | `idel` | 无 |

## 判据

- 通过：exit 后回 idel。
- 失败信号：用 launch 启动导致没有 stdin。

[返回 05 索引](../README.md)。
