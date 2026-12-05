# admittance_move

## 用途
进入导纳状态并执行期望位移（零位移用 [0,0,0]）。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 admittance_move |
| `offset` | number[3] | 是 | 无 | 期望位移 |
| `duration` | number > 0 | 是 | 无 | 保持时长 |
| `tolerance` | number ≥ 0 | 否 | 0.005 m | 超差只告警 |

## 示例

```yaml
- {type: admittance_move, duration: 25.0, offset: [0.0, 0.0, 0.0]}
```

## 判据

- 通过：状态保持 admittance，轨迹确实执行。
- 失败：TF 不可用、发布失败、控制器离开状态、轨迹被忽略。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=admittance_demo
```

[返回 05 索引](../README.md)。
