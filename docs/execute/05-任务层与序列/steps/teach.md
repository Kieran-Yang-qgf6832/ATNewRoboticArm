# teach

## 用途
进入示教状态计时，随后切回 idel。仅仿真支持。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 teach |
| `duration` | number > 0 | 是 | 无 | 保持秒数 |
| `tolerance` | number ≥ 0 | 否 | 0 | 执行忽略 |

## 示例

```yaml
- {type: teach, duration: 12.0}
```

## 判据

- 通过：最终 current_state==idel。
- 失败：执行前非 idel、切入/切回失败或超时。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=teach_demo
```

[返回 05 索引](../README.md)。
