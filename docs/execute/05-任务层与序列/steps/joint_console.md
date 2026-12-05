# joint_console

## 用途
交互式关节控制台（终端或 Qt）。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 joint_console |
| `duration` | number ≥ 0 | 否 | 3.0 | 用户输入缺省时间 |
| `tolerance` | number ≥ 0 | 否 | 0.01 rad | 超差只告警 |
| `ui` | bool | 否 | false | true=Qt，false=终端 |

## 示例

```yaml
- {type: joint_console, ui: true, duration: 3.0}
```

## 判据

- 通过：用户输入 exit/quit 或关闭窗口后步骤结束。
- 失败：执行前非 idel、Qt 不可用、无有效关节状态、轨迹被忽略。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=joint_console_ui
```

[返回 05 索引](../README.md)。
