# measure

## 用途
进入测量状态等待，随后切回 idel。仅仿真支持。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 measure |
| `duration` | number > 0 | 是 | 无 | 等待上界 |
| `tolerance` | number ≥ 0 | 否 | 0 | 执行忽略 |

## 示例

```yaml
- {type: measure, duration: 20.0}
```

## 判据

- 通过：最终 current_state==idel。
- 失败：执行前非 idel、切入/切回失败、等待超时。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=arm_measure_sim.launch.py
```

[返回 05 索引](../README.md)。
