# waypoints 家族

## 用途
验收 1..8 个用户路点的关节/笛卡尔多段轨迹。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=waypoints_joint_4
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=waypoints_cart_2
```

## 参数覆盖

| 序列 | 路点 |
| --- | --- |
| `waypoints_joint_N` | N 个关节路点 |
| `waypoints_cart_N` | N 个七维位姿路点 |

## 步骤

| 家族 | 步骤 |
| --- | --- |
| joint | reset → joint_waypoints → idel |
| cart | reset → joint_move → cart_waypoints → idel |

## 判据

- 通过：退出码 0；规划时长 > 0；终点通过路点验收。
- 失败信号：控制器拒绝规划、样本不足、duration 短于自动最短时长。

[返回 05 索引](../README.md)。
