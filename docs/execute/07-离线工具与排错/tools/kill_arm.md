# kill_arm

## 用途
终止本工作区的机械臂相关进程，清掉仿真、任务层、视觉链路的残留占用。

## 命令

```bash
./kill_arm.sh              # 直接清理
./kill_arm.sh --dry-run    # 只列出将被终止的进程
./kill_arm.sh --force      # 实机驱动在运行时放行
```

## 参数

| 参数 | 说明 |
| --- | --- |
| `--force`, `-f` | 允许终止实机驱动（`ros2_control_node` 加载 `ros2_controller_real*.yaml`） |
| `--dry-run`, `-n` | 只打印匹配结果，不发送信号 |
| `--help`, `-h` | 显示帮助 |

## 终止范围

仅当前用户的进程：

- 可执行文件或命令行位于本工作区 `install/` 下的节点（仿真控制器、任务层、视觉检测、
  基座补偿、手眼标定等）；
- 实机驱动 `ros2_control_node`（需 `--force`）；
- 通用节点：`rviz2`、`robot_state_publisher`、`static_transform_publisher`、
  `joint_state_publisher_gui`、`realsense2_camera_node`、`controller_manager spawner`；
- `ros2 bag record` / `ros2 bag play`，以及本工作区包的 `ros2 launch` / `ros2 run` 父进程。

脚本按自身位置推导工作区，不要求先 source ROS 环境，也不依赖当前目录。

## 行为

1. 列出匹配进程；检测到实机驱动且未加 `--force` 时拒绝执行，退出码 2。
2. 发送 SIGINT，等待 3 秒。
3. 对仍存活的进程发送 SIGKILL，最多再等 2 秒。
4. 复查并给出结论。

## 通过判据

- 输出「环境已清空。」，退出码 0。

## 失败信号

- 退出码 1：仍有残留，终端列出存活 PID，需手工处理。
- 退出码 2：实机驱动在运行但未加 `--force`，或参数错误；此时未发送任何信号。
- 「未发现机械臂相关进程。」：退出码 0，无需清理。
