# task_sim

## 用途
仿真 + task_runner 一条龙。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pos_move_demo
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof headless:=true show_rviz:=false
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `task_sequence` | joint_console_ui（默认） |
| `tasks_config` | 按臂型 profile |
| `arm_type` | 4dof 时必须显式传 |
| `exit_when_idle` | true |
| `startup_timeout` | 30.0 |

## 通过判据

- 序列结束且 exit_when_idle:=true 时整条 launch 关闭。

## 分步启动

先 `ros2 launch launch_pack arm_controller_test_sim.launch.py` 起控制链路，再单独
`ros2 run tasks task_runner`。仿真/实机、六轴/四轴的完整命令见
[manual_run](../05-任务层与序列/manual_run.md)。

## 失败信号

- 序列名写错；四轴漏 arm_type；Qt 序列无 DISPLAY。
