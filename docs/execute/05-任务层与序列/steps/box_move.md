# box_move

## 用途
读取视觉目标面 TF，移动到箱体驻点。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 box_move |
| `duration` | number > 0 | 是 | 无 | 运动时长 |
| `tolerance` | number ≥ 0 | 否 | 10 m（临时诊断） | 位置通过容差；原默认 0.05 m |
| `frame` | string | 否 | 由 `box_move.frame` 决定 | 视觉目标帧；`auto` 表示从共享黑板 `handover.target_frame` 读取 |
| `use_cached_snapshot` | bool | 否 | false | true 时直接使用 `box_pregrasp` 缓存的快照，跳过 `max_age` 重读与漂移检查 |
| `tool_offset` | number ≥ 0 | 否 | 顶层配置 | link6 原点到工具尖端、沿臂型 `tool_axis` 的距离 |
| `offset` | number[3] | 否 | 空 | 基座系附加位移；写 `orientation` 时按工具尖端相对面心的偏移解释 |
| `orientation` | number[4] | 否 | 空 | 自定义工具姿态四元数 `[x,y,z,w]`；写入时覆盖按面法线自动推导的姿态，`tool_offset` 沿自定义工具轴扣除 |

## 末端朝向

`box_move_tool_axis: true`（6dof 默认）时，末端姿态由臂型配置的 `tool_axis`
自动推导：把末端连杆系下的工具轴旋到目标面帧的 +Z。检测器约定
`target_face` 的 +Z 指向箱内，所以工具轴最终指向箱体表面。六种取值
（`plus_x` / `minus_x` / `plus_y` / `minus_y` / `plus_z` / `minus_z`）都支持，
不再有 `minus_x` 专用偏移。

只约束工具轴方向，绕工具轴自身的滚转仍由控制器的 5 维零空间决定。
`box_move_tool_axis: false` 时完全不控姿态，只走到目标位置。

写了 `orientation` 时，工具姿态不再由目标面法线推导，而是取给定四元数；
位置按“工具尖端 = 面心 + `offset`”计算，再沿自定义工具轴反向扣除
`tool_offset` 得到 link6 目标。用于侧立放置等工具轴不指向箱面的场景；
不写该字段时行为与旧版完全一致。

臂型 profile 校验要求 `box_move_tool_axis: true` 只能配 `full_6dof` /
`tool_axis_5d`；`xyz_q4` / `xz_axis2d` 会忽略姿态，启动前直接报错。
6dof 生产 profile 现在是 `tool_axis_5d`（joint6 固定后的 5 轴模型），
`tool_axis` 为 `minus_z`（实际末端执行器装在 link6 -z 侧）。
4dof 的 `xz_axis2d` 仍要求 `tool_axis: minus_x`（控制器 2D 映射的固有约束）。

6dof 带工具轴约束时，`box_move` 会把起点到目标按 6 段 SLERP 生成 7 个
短弧路点再下发；这是为了避开旋转向量在 ±π 附近的分量插值，避免中途
穿过单位姿态或翻到另一个 wrist 分支。位置仍是起点到目标的线性插值。

全局参数 `box_move.max_age` 按臂型配置：6dof 为 0.5 s；4dof/r1 RGB-D 分面
单帧约 1~2 s，目标 stamp 会比仿真时间旧约 1 s，因此使用 1.5 s。若换回 30 Hz 的
`red_quad`，应收回到 0.5 s。

重读目标时还要求目标 stamp **不早于本次 acquire 开始**（`require_fresh_stamp`，
默认 true）；换层/换块后不会把放置前的旧目标当成新目标。`use_cached_snapshot: true`
按设计跳过该检查，直接使用 `box_look` / `box_pregrasp` 缓存的快照。

## 示例

```yaml
- {type: box_move, duration: 4.0, tolerance: 0.06, offset: [0.0, 0.0, -0.05]}
```

## 判据

- 通过：末端位置残差 ≤ tolerance。
- 失败：目标无效/过期、帧名不符、TF 失败、IK 数值失败、预检拒绝、位置超限。

## 当前诊断默认（临时）

2026-12-11 为观察 IK 停滞点，六轴链路临时把位置通过容差放到 **10 m**、
工具轴通过容差放到 **180°**（`kDefaultBoxTolerance`、
`kMaxPositionPassTolerance`、`6dof.yaml`、`tasks.yaml`）。这等价于无限大：
预检不会因位置或轴残差拒绝，`box_move` 总会执行到 IK 从当前位形出发的
停滞点。原始语义（5 cm / 5°）见 ADR 2026-11-21/1648；诊断结束后应回退。
四轴配置未改。

## 对应命令

```bash
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=box_move_demo
```

[返回 05 索引](../README.md)。
