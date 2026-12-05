# box_move

## 用途
读取视觉目标面 TF，移动到箱体驻点。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 box_move |
| `duration` | number > 0 | 是 | 无 | 运动时长 |
| `tolerance` | number ≥ 0 | 否 | 0.05 m | 位置通过容差 |
| `frame` | string | 否 | target_face | 视觉目标帧 |
| `tool_offset` | number ≥ 0 | 否 | 顶层配置 | 四轴 0.1165 |
| `offset` | number[3] | 否 | 空 | 基座系附加位移 |

全局参数 `box_move.max_age` 当前为 1.5 s：r1 RGB-D 分面单帧约 1~2 s，目标 stamp
会比仿真时间旧约 1 s；若换回 30 Hz 的 `red_quad`，应收回到 0.5 s。

## 示例

```yaml
- {type: box_move, duration: 4.0, tolerance: 0.06, offset: [0.0, 0.0, -0.05]}
```

## 判据

- 通过：末端位置残差 ≤ tolerance。
- 失败：目标无效/过期、帧名不符、TF 失败、预检拒绝、位置超限。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=box_move_demo
```

[返回 05 索引](../README.md)。
