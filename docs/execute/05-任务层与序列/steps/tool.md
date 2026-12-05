# tool

## 用途
发布末端执行器开关量，不改变控制器状态。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 tool |
| `action` | string | 是 | 无 | tool.on/off 语义名或 on/off |
| `duration` | number | 否 | 0 | 执行忽略 |
| `tolerance` | number ≥ 0 | 否 | 0 | 执行忽略 |

## 示例

```yaml
- {type: tool, action: suck}
```

## 判据

- 通过：Bool 消息成功发布。
- 失败：publisher 不可用；action 未匹配语义名。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pick_demo
```

[返回 05 索引](../README.md)。
