# troubleshooting

## 用途
症状 → 命令卡索引。

## 命令

| 症状 | 命令卡 |
| --- | --- |
| 检测慢/丢帧 | [view_sim](../03-视觉链路/view_sim.md) |
| TargetFace 无效 | [view](../03-视觉链路/view.md) / [check_sim_vision](../03-视觉链路/check_sim_vision.md) |
| 天块双拼失败 | [skyblock](../03-视觉链路/skyblock.md) |
| 多路点尖峰/过冲 | [waypoint_check](tools/waypoint_check.md) |
| 角容差怀疑失效 | [ab_axis_tolerance](tools/ab_axis_tolerance.md) |
| bag 出图缺曲线 | [plot_rosbag](tools/plot_rosbag.md) |
| 抓块落点错 | [check_grab_4dof](tools/check_grab_4dof.md) |
| USB/状态超时 | [phase-1](../04-实机首次运行与标定/phase-1-safety-usb.md) |
| 力矩方向错 | [phase-5](../04-实机首次运行与标定/phase-5-torque-direction.md) |
| 断链后仍运动 | [phase-6](../04-实机首次运行与标定/phase-6-disconnect-check.md) |
| 序列预期失败 | [edge-cases](../05-任务层与序列/sequences/edge-cases.md) |

## 参数

无。

## 通过判据

按对应命令卡的判据验收。

## 失败信号

文档链接检查用 `bash docs/tools/check_quality.sh`。
