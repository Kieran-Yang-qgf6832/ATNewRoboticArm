# usb_stereo 大地块按层选面（下层顶面、上层侧面）

- 日期：2026-12-13 16:56
- 类型：行为变化 / 新增参数 / 验证
- 相关：[ADR-20261213-1656](../../adr/2026-12-13/1656-usb_stereo大地块按层选面.md)、
  [usb_stereo 执行文档](../../execute/03-视觉链路/usb_stereo.md)

## 变更

- `usb_stereo_detector` 大地块面语义由「一律最正对相机的可见面」改为按层：
  `layer==0`（最底层，含单层）发顶面（`POS_BOX_TOP`）；`layer>=1` 发四个水平
  侧面中最朝向 `base_link` 原点的一面（`POS_DEPTH_CLOUD`）。
- 新增 `big_face_mode` 参数（默认 `layered`；`frontal` 回退旧行为），
  `view.launch.py` / `view_sim.launch.py` 同步暴露。
- 天空块仍发顶面，`target_face_big` / `target_face_sky` 话题与 TF 名不变。

## 兼容性

- 任务层 `handover_box_pregrasp.yaml` 等仍使用 `frame: target_face_big`，接口不变。
- 选块顺序不变，默认目标块不变；只有面语义按层变化。
- `position_source`：顶面 `POS_BOX_TOP`(3)、侧面 `POS_DEPTH_CLOUD`(2)。

## 验证

- `view/usb_stereo/test`：15 项通过、1 项跳过。
- few 2+1 仿真：`/target_face_big` top_face 验收 PASS（顶面心 4.94mm、法线 0°、
  `position_source=3`）。
- three_layers 6+2 仿真：上层块 face 验收 PASS（锁定 `-X'` 朝基座面、
  面心 16.84mm、法线 2.86°、`position_source=2`）。