# idel

## 用途
切回 idel 并锁定当前位置。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 idel |
| `duration` | number | 否 | 0 | 执行忽略 |
| `tolerance` | number ≥ 0 | 否 | 0 | 执行忽略 |

## 示例

```yaml
- {type: idel}
```

## 判据

- 通过：current_state 在 step_timeout 内变为 idel。
- 失败：写 exp_state 失败或超时仍非 idel。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=reset_only
```

[返回 05 索引](../README.md)。
