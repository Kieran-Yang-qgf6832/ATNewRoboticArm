# joint_move

## 用途
发布两点关节轨迹到命名点或直接给定的关节角。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 joint_move |
| `to` | string | 二选一 | 无 | 引用 points |
| `target` | number[] | 二选一 | 无 | 关节角，长度=关节数 |
| `duration` | number > 0 | 是 | 无 | 轨迹时长 |
| `tolerance` | number ≥ 0 | 否 | 0.01 rad | 超差只告警 |

## 示例

```yaml
- {type: joint_move, to: ready, duration: 3.0}
```

## 判据

- 通过：状态保持 joint_traj，轨迹确实执行。
- 失败：无有效关节状态、维度不符、发布失败、控制器离开状态、轨迹几乎没动。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=reset_then_joint
```

[返回 05 索引](../README.md)。
