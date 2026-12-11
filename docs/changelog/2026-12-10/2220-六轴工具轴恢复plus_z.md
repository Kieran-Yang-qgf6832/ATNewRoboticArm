# 六轴工具轴恢复 plus_z

日期：2026-12-10 22:20
类型：配置修复 / 文档 / 验证

## 变化

- `src/arm_controller/config/arms/6dof.yaml` 的 `tool_axis` 从工作区的
  `minus_z` 恢复为 `plus_z`（与 HEAD 一致）。几何依据：`link6.STL` 的 z 范围
  `[0, +0.0390]` 与 `tool_offset=0.039` 对齐，`ee_site` 在 `(0,0,+0.05)`；
  四轴 `link4.STL` 到 `-0.1165` 也等于其 `tool_offset`/`ee_site`，同一条
  「网格末端 = 工具端」规律。
- 交接区命令与文档统一回 `plus_z`：
  `docs/execute/六轴交接区带视觉仿真`、
  `docs/execute/03-视觉链路/usb_stereo.md`、
  `docs/execute/05-任务层与序列/sequences/handover_grasp_probe.md`；
  `tasks.yaml` 的 `handover_grasp_probe` 注释同步。
- 修正 ADR 1820、changelog 1820 与 ADR 索引里「6dof 当前 minus_z」的表述：
  `minus_z` 只是当时覆盖通用轴分支的临时冒烟值，不是六轴生产配置。

## 影响与迁移

- 手动 `ros2 run tasks task_runner` 的 `-p tool_axis:=plus_z` 必须与 profile
  一致；该路径不读 profile，写错会重现这次的末端翻转。
- `box_move` 现在把实际工具（link6 +z）对到目标面 +Z（指向箱内）。
- 近侧交接区抓取的可达性/碰撞阻塞不变，`handover_grasp_probe` 仍可能预检拒绝。

## 验证

- headless 复跑 `handover_grasp_probe`：`executor: tool_axis=plus_z`；
  `box_move: tool_axis=plus_z target axis(base_link) [1.000 -0.008 -0.000], axis error 0.000001 deg`；
  预检拒绝 `0.256036 m / 69.756 deg`（既有近侧可达性阻塞），退出码 1。
- 缺陷记录见
  [2026-12-10/2220](../../bugs/2026-12-10/2220-六轴工具轴误配minus_z.md)。
