# reset

## 用途
复位控制器并等待回到 idel。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 reset |
| `duration` | number | 否 | 0 | 执行忽略 |
| `tolerance` | number ≥ 0 | 否 | 0 | 执行忽略 |

## 示例

```yaml
- {type: reset}
```

## 判据

- 通过：控制器从 reset 回到 idel。
- 失败：执行前非 idel、写 exp_state 失败、超时未回 idel。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=reset_only
```

[返回 05 索引](../README.md)。
