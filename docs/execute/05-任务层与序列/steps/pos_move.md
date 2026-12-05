# pos_move

## 用途
移动到基座系绝对位置，可选只约束工具轴。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 pos_move |
| `to` | string | 二选一 | 无 | 引用 positions |
| `position` | number[3] | 二选一 | 无 | 绝对坐标 |
| `duration` | number > 0 | 是 | 无 | 轨迹时长 |
| `orientation` | number[4] | 否 | 无 | 工具轴四元数 |
| `max_drift_deg` | number ≥ 0 | 否 | 10 | 与 orientation 互斥 |
| `tolerance` | number ≥ 0 | 否 | 0.005 m | 位置残差 |

## 示例

```yaml
- {type: pos_move, to: below_ready_5cm, duration: 2.0}
```

## 判据

- 通过：位置通过；有 orientation 时工具轴误差 ≤ 5°。
- 失败：to/position 冲突、四元数非法、预检拒绝、轨迹被忽略、工具轴超限。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pos_move_demo
```

[返回 05 索引](../README.md)。
