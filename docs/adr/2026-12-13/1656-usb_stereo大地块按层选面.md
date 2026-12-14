# usb_stereo 大地块按层选面（下层顶面、上层侧面）

- 日期：2026-12-13 16:56
- 状态：已实施（单元测试 + few/three_layers 仿真验收通过）
- 相关：[usb_stereo 执行文档](../../execute/03-视觉链路/usb_stereo.md)、
  [双目视觉接入 view 包](../2026-12-09/1044-双目视觉接入view.md)、
  [usb_stereo 双目标 TF 与任务层按帧选择](../2026-12-09/2030-usb_stereo双目标TF与任务层按帧选择.md)

## 背景

`usb_stereo_detector` 原先对大地块统一发布 `frontal_face`：六个面中最正对相机的
可见面（通常为侧面）。实际抓取需要按层区分：多层柱最底层（含单层）的顶面完全暴露，
适合顶面位姿；上层/中层上方仍有块，只能从侧面接近。原逻辑不区分层，也无法保证
上层发的是侧面（相机较高时 `frontal_face` 可能选中顶面/底面）。

约束：任务层只消费 `target_face_big` 一路 TF（`handover_box_pregrasp.yaml` 等固定
`frame: target_face_big`），本次不扩展为多层多路发布。

## 决策

1. 保持单路 `target_face_big` 与选块顺序不变（先近组、组内 z 降序，最上层优先）。
2. 层号按选中块自身高度判定：`layer = round((z − size_z/2) / size_z)`，`size_z` 为
   块高；`layer == 0` 即最底层，单层块也是 0。
3. `layer == 0` → 发布顶面（面心 = 块心 + 半高·世界 +Z，法线 +Z，
   `position_source=POS_BOX_TOP`）。
4. `layer >= 1` → 发布侧面：在块局部 ±x/±y 四个水平侧面中，选外法线与
   「面心→base_link 原点」方向夹角最小的一面；不可见也按检测块位姿推算，
   `position_source=POS_DEPTH_CLOUD`。
5. 新增 `big_face_mode` 参数：默认 `layered`（上述新行为），`frontal` 回退原
   「六面中最正对相机的可见面」。实机/仿真 launch 同步暴露该参数。

## 验收

- `view/usb_stereo/test`：15 项通过、1 项跳过；新增单层顶面、两层上层侧面、
  三层中/上层侧面与下层顶面、块 yaw 选面、`frontal` 回退断言。
- few 2+1 仿真（`scene_vision_stereo_few.xml`）：`check_sim_vision` top_face 模式
  10 帧 PASS，顶面心误差 4.94 mm、法线夹角 0°、`position_source=3 x10`。
- three_layers 6+2 仿真：上层块 `check_sim_vision` face 模式 10 帧 PASS，
  锁定 `-X'` 面（朝基座），面心误差 16.84 mm、法线夹角 2.86°、
  `position_source=2 x10`。

## 后果

- 下游任务不变：仍读 `target_face_big` TF；顶面目标的面 +Z 指向箱内，任务层
  `normal_base = -q_face*(0,0,1)` 得到朝外法线，目标点沿法线向外偏移。
- 单路发布每帧只能表达选中的那一个块；多层柱的下层只有在其被选中时才会发顶面。
- 朝基座侧面可能背对相机，定位精度依赖块整体位姿估计；`big_face_mode:=frontal`
  可在异常场景一键回退对比。