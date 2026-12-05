# joint_waypoints

## 用途
执行 1..8 个关节空间路点。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 joint_waypoints |
| `waypoints` | number[][] | 是 | 无 | 1..8 个关节路点 |
| `duration` | number > 0 | 否 | 0 | 0=自动规划 |
| `tolerance` | number ≥ 0 | 否 | 0.01 rad | 终点残差 |

## 示例

```yaml
- {type: joint_waypoints, waypoints: [[0.4, 0.6, -0.6, 0.4], [0.8, 1.2, -1.2, 0.8]]}
```

## 判据

- 通过：规划出正时长、状态保持、终点通过运动检测。
- 失败：路点数 0 或 >8、维度错误、无规划时长、控制器离开状态、轨迹被忽略。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=waypoints_joint_4
```

[返回 05 索引](../README.md)。
