# box_move 按 tool_axis 通用对齐面 +Z

日期：2026-12-10 18:20
状态：已采纳（gtest 与仿真冒烟通过；后续修正：6dof 生产工具轴为 plus_z）

## 背景

`box_move` 旧实现只覆盖两种轴：`plus_z` 直接透传 `target_face` 四元数，
`minus_x` 额外加 2° 倾斜与 8° yaw 避奇异。`robot_msgs::tool_axis::supports_box_move`
把可配置轴白名单收紧到这两种，`arm_profile.py` 也在启动前拒绝其他轴。

这带来两个问题：

- `minus_z` 等轴虽然能通过 `tool_axis` 解析，但 box_move 会把工具轴对到面 -Z
  （背向箱内），或直接被白名单拒绝；
- 每个新轴都要再加一条专用分支，行为不一致。

## 决策

1. 新增纯函数 `make_box_tool_orientation(face_quaternion, tool_axis)`：
   `q_tool = q_face · R`，`R` 把末端连杆系下的 `tool_axis` 旋到面帧 +Z。
   六种轴走同一套最小旋转；反平行（如 `minus_z` 对面 +Z）时取与工具轴
   不平行的参考轴叉乘，得到确定的旋转轴，不报错。
2. 删除 `minus_x` 的 2°/8° 特例。4dof 的 `box_move_tool_axis=false` 本来就不
   执行该分支，默认行为不变。
3. 保留 `box_move_tool_axis` 开关：true = 自动对齐，false = 只控位置。
4. 删除 `supports_box_move` 轴白名单；`arm_profile` 改为校验
   「`box_move_tool_axis: true` 只允许 `full_6dof` / `tool_axis_5d`」。
   `xyz_q4` / `xz_axis2d` 会忽略姿态目标，必须在启动前拒绝（C6）。
   `xz_axis2d` 继续要求 `tool_axis: minus_x`，本次不动控制器 2D 映射。
5. 只约束工具轴方向，继续使用位置 + 工具轴 5 维轨迹；绕工具轴的滚转自由。

## 备选与取舍

- **保留 minus_x 特例**：代码里两套语义并存，任意轴行为不一致，放弃。
- **连 xz_axis2d 一起放开**：xz_axis2d 的指向坐标是绕世界 +z 的 yaw + 仰角
  pitch，工具轴竖直时 `n.x=n.y=0` 数学奇异，而「对准面 +Z」正容易压到竖直；
  需要重写控制器参数化并重做可达性回归，超出本轮范围，放弃。
- **新增步骤级 orientation 字段**：用户要的是按臂型配置自动推导，不是逐步覆盖，
  放弃。

## 后果

- 六轴任意 `tool_axis` 可直接用于 box_move；4dof 默认仍为纯位置，行为不变。
- `tool_offset` 的语义明确为「link6 原点到工具尖端、沿 tool_axis 的距离」。
  位置公式 `面心 - tool_offset · 面 +Z` 对任意轴都成立。
- 现有 6dof 粗定位点（按 plus_z 计算）在 minus_z 下可能不可达，需要单独调点；
  这不是朝向算法的失败。
- `handover_grasp_probe` 同步改为视觉驱动：粗定位 `handover_pregrasp` 后接
  `box_move frame: target_face_big`，删除旧的 `handover_grasp` 固定关节点。
  该探针仍因目标块碰撞而预期失败，但现在可直接验证目标帧选择与工具轴对齐。

## 验证

- 新增 `tasks/test/test_box_orientation.cpp`：六种轴 × 5 个面姿态，
  工具轴与面 +Z 夹角全部 < 1e-6°（gtest 通过）。
- headless 6dof 仿真（`scene_vision_raised.xml` + `frontal` + `box_move_demo`）：
  日志 `tool_axis=minus_z ... axis error 0.000000 deg`。
- 同次冒烟运动预检拒绝：旧 `box_pregrasp` 下最近可达位姿差 0.6578 m /
  114.4°，属 minus_z 的几何可达性问题，另记。
- 交接区视觉探针冒烟：`box_move frame: target_face_big` 取到目标，
  `tool_axis=minus_z ... axis error 0.000000 deg`；预检按预期拒绝，
  最近可达差 0.2291 m / 65.45°。

## 后续修正（2026-12-10 22:20）

本 ADR 验证阶段曾把 6dof profile 临时设为 `minus_z` 来覆盖「任意轴」分支；
`minus_z` 不是六轴的生产值。`link6.STL` 的 z 范围是 `[0, +0.0390]`，与
`tool_offset=0.039` 对齐，`ee_site` 也在 `+0.05`，因此六轴工具轴是 `plus_z`。
已恢复 `6dof.yaml` 与交接区命令/文档；上面 `minus_z` 的冒烟结论只用于证明
通用轴分支可工作，不代表六轴实际朝向。详见
[缺陷记录](../../bugs/2026-12-10/2220-六轴工具轴误配minus_z.md)。
## 后续更正（2026-12-11 20:35）

实际观察表明末端执行器装在 link6 **-z** 侧，`link6.STL` 的 +z 是法兰/腕部
本体；六轴 profile 已改为 `minus_z`。上面 2026-12-10 22:20 的 `plus_z`
结论只描述 STL 法兰几何，不再是生产工具轴。本次同时修复了通用轴分支把
目标面 +Z 硬编码成局部 +z 的缺陷。详见
[ADR 2026-12-11/2035](../2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)。
