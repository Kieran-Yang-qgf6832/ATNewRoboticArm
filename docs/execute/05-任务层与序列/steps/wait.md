# wait

## 用途
等待指定秒数，不切换控制器状态。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 wait |
| `duration` | number > 0 | 是 | 无 | 等待秒数 |
| `tolerance` | number ≥ 0 | 否 | 0 | 语法允许，执行忽略 |

## 示例

```yaml
- {type: wait, duration: 1.5}
```

## 判据

- 通过：睡满 duration 且 ROS 正常。
- 失败：缺 duration 或 duration ≤ 0。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pick_demo
```

[返回 05 索引](../README.md)。
