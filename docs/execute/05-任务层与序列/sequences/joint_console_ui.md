# joint_console_ui

## 用途
Qt 交互式关节运动（arm_task_sim 默认）；窗口中的当前值、目标值与限位均为弧度。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py
ros2 run tasks task_runner --ros-args -p use_sim_time:=true -p task_sequence:=joint_console_ui
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `ui` | true |

## 步骤

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `joint_console` | ui true, duration 3.0 |
| 2 | `idel` | 无 |

## 判据

- 通过：Exit 后回 idel。
- 失败信号：无 DISPLAY/WAYLAND_DISPLAY。

[返回 05 索引](../README.md)。
