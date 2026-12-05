# cart_move

## 用途
相对当前末端位姿做基座系笛卡尔平移。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 cart_move |
| `offset` | number[3] | 是 | 无 | [dx,dy,dz] |
| `duration` | number > 0 | 是 | 无 | 轨迹时长 |
| `tolerance` | number ≥ 0 | 否 | 0.005 m | 超差只告警 |

## 示例

```yaml
- {type: cart_move, offset: [0.05, 0.0, 0.0], duration: 2.0}
```

## 判据

- 通过：状态保持 cart_traj，轨迹确实执行。
- 失败：TF 不可用、发布失败、控制器预检拒绝或离开状态、轨迹被忽略。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=ready_then_cart
```

[返回 05 索引](../README.md)。
