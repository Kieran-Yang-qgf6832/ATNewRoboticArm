# edge-cases

## 用途
预期失败/内部观测序列的查表，不作为演示入口。

## 命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=<下方序列名>
```

## 参数覆盖

| 序列 | 预期 |
| --- | --- |
| `reset_then_cart` | 下发前拒绝，退出码 1 |
| `unreachable_near` | 下发前拒绝，退出码 1 |
| `unreachable_far` | 下发前拒绝，退出码 1 |
| `pos_move_near` | 下发前拒绝，退出码 1 |
| `pos_axis_limit_probe` | 两档阈值观测，不能作为 A/B 证明 |
| `box_move_low` | 预检拒绝，臂不动，退出码 1 |
| `real_compat_joint6_lock` | joint6 锁死验证，退出码 1 |

## 步骤

见各 YAML 的 `sequences` 段。

## 判据

- 通过：预期失败序列退出码 1，且下发前拒绝、机械臂不运动。
- 失败信号：预期失败序列意外通过，或先大段运动再中止。

[返回 05 索引](../README.md)。
