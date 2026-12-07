# joint_console

## 用途
交互式关节控制台（终端或 Qt）；关节角按**弧度**输入和显示。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 joint_console |
| `duration` | number ≥ 0 | 否 | 3.0 | 用户输入缺省时间 |
| `tolerance` | number ≥ 0 | 否 | 0.01 rad | 超差只告警 |
| `ui` | bool | 否 | false | true=Qt，false=终端 |

## 输入单位与门禁

终端提示、目标回显与 Qt 窗口的 `Current/Target/Limits` 全部使用 rad；窗口目标框显示
4 位小数、步进 0.01 rad。`joint_limits.max_step_rad` 与每关节 `min`/`max` 同样按弧度
填写，超限只提示重输，不下发运动。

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
