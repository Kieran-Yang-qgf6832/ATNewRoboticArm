# box_move

## 用途
读取视觉目标面 TF，移动到箱体驻点。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 box_move |
| `duration` | number > 0 | 是 | 无 | 运动时长 |
| `tolerance` | number ≥ 0 | 否 | 0.05 m | 位置通过容差 |
| `frame` | string | 否 | 由 `box_move.frame` 决定 | 视觉目标帧；usb_stereo 写 `target_face_big` / `target_face_sky` |
| `tool_offset` | number ≥ 0 | 否 | 顶层配置 | link6 原点到工具尖端、沿臂型 `tool_axis` 的距离 |
| `offset` | number[3] | 否 | 空 | 基座系附加位移 |

## 末端朝向

`box_move_tool_axis: true`（6dof 默认）时，末端姿态由臂型配置的 `tool_axis`
自动推导：把末端连杆系下的工具轴旋到目标面帧的 +Z。检测器约定
`target_face` 的 +Z 指向箱内，所以工具轴最终指向箱体表面。六种取值
（`plus_x` / `minus_x` / `plus_y` / `minus_y` / `plus_z` / `minus_z`）都支持，
不再有 `minus_x` 专用偏移。

只约束工具轴方向，绕工具轴自身的滚转仍由控制器的 5 维零空间决定。
`box_move_tool_axis: false` 时完全不控姿态，只走到目标位置。

臂型 profile 校验要求 `box_move_tool_axis: true` 只能配 `full_6dof` /
`tool_axis_5d`；`xyz_q4` / `xz_axis2d` 会忽略姿态，启动前直接报错。
6dof 生产 profile 现在是 `tool_axis_5d`（joint6 固定后的 5 轴模型）。
4dof 的 `xz_axis2d` 仍要求 `tool_axis: minus_x`（控制器 2D 映射的固有约束）。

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
