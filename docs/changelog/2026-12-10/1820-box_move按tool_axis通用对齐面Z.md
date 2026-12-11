# box_move 按 tool_axis 通用对齐面 +Z

日期：2026-12-10 18:20
类型：行为变化 / 接口放宽 / 验证

## 变化

- `box_move` 在 `box_move_tool_axis: true` 时按臂型 `tool_axis` 自动推导末端
  姿态：把工具轴旋到 `target_face` 的 +Z（指向箱内）。六种轴
  `plus_x` / `minus_x` / `plus_y` / `minus_y` / `plus_z` / `minus_z` 都支持。
- 删除 `minus_x` 专用的 2° 倾斜 + 8° yaw 特例；所有轴统一用最小旋转。
- `minus_z` 等反平行情况使用确定性垂直轴补全，不再因旋转轴不唯一而失败。
- 删除 `robot_msgs::tool_axis::supports_box_move` 白名单。
- `arm_profile.py` 新增校验：`box_move_tool_axis: true` 只允许
  `task_mapping` 为 `full_6dof` / `tool_axis_5d`；`xyz_q4` / `xz_axis2d`
  会在启动前报错。`xz_axis2d` 仍要求 `tool_axis: minus_x`。
- `tool_offset` 的文档语义改为「link6 原点到工具尖端、沿 tool_axis 的距离」；
  位置计算不变（面心 - tool_offset · 面 +Z）。
- `box_move` 日志新增目标工具轴（基座系）与轴线误差，便于冒烟核对。
- `handover_grasp_probe` 改为视觉驱动：`reset` → `ready` →
  `joint_move handover_pregrasp` 粗定位 → `box_move frame: target_face_big` →
  `idel`；删除未再使用的 `handover_grasp` 固定关节点和旧文档中的
  `tool_axis:=plus_z` 覆盖。失败点从旧的 joint3 残差/轨迹忽略前移到
  `box_move` 目标检查与预检拒绝。

## 验证

- 新增 gtest `tasks/test_box_orientation.cpp`：六种轴 × 5 个面姿态，
  对齐误差全部 < 1e-6°，通过。
- headless 6dof 视觉冒烟（`scene_vision_raised.xml`、`target_face_mode:=frontal`、
  `box_move_demo`）：日志
  `tool_axis=minus_z target axis(base_link) [0.858 0.513 -0.000], axis error 0.000000 deg`。
- 同次冒烟的运动预检拒绝：旧 `box_pregrasp` 下最近可达位姿差 0.6578 m /
  114.4°；属 minus_z 几何可达性，需另调粗定位点，不影响朝向算法结论。
- 交接区视觉探针冒烟（`scene_vision_stereo.xml` + `usb_stereo` +
  `handover_grasp_probe`）：`box_move` 取到 `target_face_big`（target age
  0.274 s），日志 `tool_axis=minus_z ... axis error 0.000000 deg`；
  控制器预检按预期拒绝，最近可达差 0.2291 m / 65.45°。

## 已知影响

- 之前依赖 `supports_box_move` 只放行 plus_z/minus_x 的启动路径会放宽为六轴；
  映射不兼容的配置由 profile 校验拦截。
- 4dof 默认 `box_move_tool_axis: false`，行为与之前一致。

## 后续修正（2026-12-10 22:20）

验证阶段为了覆盖通用轴分支，把 6dof profile 与交接区命令临时改成了
`minus_z`；该值不是六轴的生产配置。`link6.STL` 的 z 范围 `[0, +0.0390]`
与 `tool_offset=0.039` 对齐，六轴工具轴实际是 `plus_z`。已恢复
`6dof.yaml` 与交接区命令/文档，详见
[六轴工具轴恢复 plus_z](2220-六轴工具轴恢复plus_z.md)。
