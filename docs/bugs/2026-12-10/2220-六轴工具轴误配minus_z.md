# 六轴工具轴误配 minus_z，交接区 box_move 把工具翻向箱外

- 日期：2026-12-10 22:20
- 严重度：高（末端朝向整体翻转；预检拒绝，抓取不可执行）
- 状态：已更正（2026-12-11 实际工具端在 link6 -z，6dof 已改 minus_z；见 O43）
- 相关：[ADR 2026-12-10/1820](../../adr/2026-12-10/1820-box_move按tool_axis通用对齐面Z.md)、
  [变更 2026-12-10/2220](../../changelog/2026-12-10/2220-六轴工具轴恢复plus_z.md)、
  [O43 2026-12-11/2035](../2026-12-11/2035-minus_z工具轴目标与短弧路径.md)

> 后续更正（2026-12-11 20:35）：实际末端执行器装在 link6 **-z** 侧，
> 六轴 profile 已改为 `minus_z`；本文的 `plus_z` 结论只适用于
> `link6.STL` 法兰几何。见
> [ADR 2026-12-11/2035](../../adr/2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)。

## 现象

六轴仿真运行 `handover_grasp_probe` 时，`box_move` 计算出的目标工具轴指向箱外，
机械臂末端朝向与 `handover_pregrasp` 的接近方向相反；控制器在运动前预检拒绝。
日志特征：

- `executor: tool_axis=minus_z, box_move_tool_axis=true`；
- `box_move: tool_axis=minus_z target axis(base_link) [...]`；
- 预检 `the nearest reachable pose is still ... away in tool-axis direction`。

## 分析

1. `src/arm_controller/config/arms/6dof.yaml` 在工作区里被未提交地改成了
   `tool_axis: minus_z`（HEAD 仍为 `plus_z`）。
2. 交接区三终端流程用手动 `ros2 run tasks task_runner`，**不读臂型 profile**；
   真正生效的是命令行 `-p tool_axis:=minus_z`。因此改 profile 不会改变任务层
   的取值，这是「配置文件没生效」观感的来源。
3. 几何契约显示六轴工具端在 link6 **+z**：
   - `link6.STL` 的 z 范围是 `[0, +0.0390]`，与 `box_move.tool_offset=0.039` 完全对齐；
   - MJCF `ee_site` 在 `(0, 0, +0.05)`；
   - 四轴 `link4.STL` 在 x 方向到 `-0.1165`，正好等于其 `tool_offset` 与
     `ee_site`，且四轴 `tool_axis=minus_x`。这建立了「最后一节网格末端 = 工具端」
     的判定规律。
4. `minus_z` 下 `make_box_tool_orientation` 把 link6 **−z** 对到目标面 +Z，
   实际工具（+z）被翻到箱外；同时 `handover_pregrasp` 是按 +z 求的
   （FK：link6 +z 朝下，工具尖正对块顶），两侧旋转量叠加，表现为朝向错误与
   大角度工具轴残差。

## 修复

- `src/arm_controller/config/arms/6dof.yaml`：`tool_axis: plus_z`。
- 交接区命令与文档统一回 `plus_z`：
  `docs/execute/六轴交接区带视觉仿真`、
  `docs/execute/03-视觉链路/usb_stereo.md`、
  `docs/execute/05-任务层与序列/sequences/handover_grasp_probe.md`，
  以及 `src/tasks/config/tasks.yaml` 的 `handover_grasp_probe` 注释。
- 修正 ADR/changelog 1820 与 ADR 索引中「6dof 当前 minus_z」的表述：
  该值只是覆盖通用轴分支的临时冒烟值，不是六轴生产配置。

## 验证

2026-12-10 22:20 headless 复跑（`scene_vision_stereo.xml` + `usb_stereo` +
`handover_grasp_probe`）：

- `executor: tool_axis=plus_z, box_move_tool_axis=true`；
- `box_move: frame 'target_face_big' ... face normal(base_link) [-1.000 0.008 0.000]`；
- `box_move: tool_axis=plus_z target axis(base_link) [1.000 -0.008 -0.000], axis error 0.000001 deg`；
- 目标工具轴已指向箱内（目标面的 +Z），朝向链路正确；
- 预检仍拒绝：`the nearest reachable pose is still 0.256036 m away in position and 69.756 deg away in tool-axis direction`，退出码 1。该失败是
  [ADR 2026-12-10/1418](../../adr/2026-12-10/1418-六轴近远侧场景与5D抓取验收.md)
  记录的近侧可达性/碰撞阻塞，不是工具轴问题。

## 教训

- 手动 `ros2 run` 不读臂型 profile；`-p tool_axis` 必须与 profile 同步。
  每次复跑先核对启动日志 `executor: tool_axis=...`。
- 工具轴符号不要只靠注释推断；用最后一节网格的几何范围与 `tool_offset`
  对齐来判定（四轴 `-x` 已验证同一规律）。
