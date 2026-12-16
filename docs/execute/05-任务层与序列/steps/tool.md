# tool

## 用途
发布末端执行器开关量，不改变控制器状态。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 tool |
| `action` | string | 是 | 无 | tool.on/off 语义名或 on/off |
| `payload` | string 或 map | 否 | 继承 | `suck` 时要锁定的负载；名称引用 `payloads.yaml` 或内联 `{mass,size,offset,yaw}` |
| `duration` | number | 否 | 0 | 执行忽略 |
| `tolerance` | number ≥ 0 | 否 | 0 | 执行忽略 |

## 负载时序

- `suck`：`/tool_cmd` ON 成功后把该 step 的 payload（未写则用当前继承值）写入控制器；
  当前没有有效负载时 step 失败。
- `release`：`/tool_cmd` OFF 成功后把控制器负载清零。
- 详见 [13-负载配置与动力学补偿](../../13-负载配置与动力学补偿.md)。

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
