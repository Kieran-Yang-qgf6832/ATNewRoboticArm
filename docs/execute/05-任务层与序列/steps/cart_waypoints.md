# cart_waypoints

## 用途
执行 1..8 个七维位姿路点。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 cart_waypoints |
| `waypoints` | number[7][] | 是 | 无 | [x,y,z,qx,qy,qz,qw] |
| `duration` | number > 0 | 否 | 0 | 0=自动规划 |
| `tolerance` | number ≥ 0 | 否 | 0.005 m | 终点 xyz 残差 |

## 示例

```yaml
- {type: cart_waypoints, waypoints: [[-0.317929, 0.014646, 0.554317, 0, 0, 0, 1]]}
```

## 判据

- 通过：规划成功、状态保持、终点 xyz 通过运动检测。
- 失败：TF 不可用、路点非法、无规划时长、控制器离开状态、轨迹被忽略。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=waypoints_cart_2
```

[返回 05 索引](../README.md)。
