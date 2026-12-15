# usb_stereo 检测算法等价重构与单线程

- 状态：已采纳（仿真验收通过）
- 日期：2026-12-15 11:27
- 相关：[usb_stereo 执行说明](../../execute/03-视觉链路/usb_stereo.md)、
  [变更记录](../../changelog/2026-12-15/1127-usb_stereo检测算法等价重构降CPU.md)

## 背景

`handover_pick_place_demo`（headless）中 `usb_stereo_detector` 平均 CPU 70.37%，
是除 `ros2_control_node` 外最大的资源占用方。cProfile 显示单帧 `recognize()` 约
66~95 ms，热点集中在 SGBM、`merge_blue_groups` 的重复建树与重复过滤、
`mask.sum()` 全图重复求和、逐标签布尔扫描以及理想标定下的重复 `cv2.remap`。

## 决策

在不改变检测结果、不降低 5 Hz 检测节拍的前提下，按实测热点做等价重构：

1. `Detection` 增加懒加载 `visible_pixels` 缓存，替代多处 `mask.sum()`；
2. `merge_blue_groups` 预计算各簇蓝点、按簇缓存 `cKDTree`，并用包围盒下界
   提前跳过不可能合并的簇对，保持原有贪心合并顺序；
3. `segment_by_color` 与 pipeline 的标签遍历改为 stable `argsort` +
   `searchsorted` 分组，避免逐标签全量布尔扫描；
4. SGBM ROI 包围盒改用 `cv2.boundingRect`，省去 `nonzero` 的整图坐标数组；
5. RANSAC 复用固定初态的局部 RNG，`make_quaternion` 用半角三角直接计算；
6. 标定映射为恒等时跳过 `cv2.remap`（仿真标定即恒等，uint8 图像逐像素一致）；
7. `usb_stereo_detector` 内调用 `cv2.setNumThreads(1)`：5 Hz 周期有 200 ms 预算，
   单线程把并行开销降下来，SGBM 输出不变。

不做数值近似（未启用 position/size 1 mm、quaternion 0.001、visible_pixels ±5%
的容差）；不改 `TargetFace` 消息、topic/frame 名、launch 启动方式、
`detection_ui` 进程调度与 5 Hz 对外节奏。

## 被否方案

- 降低检测频率、图像分辨率或 SGBM 参数：会直接改变检测性能与精度，违背约束；
- 整体重写检测 pipeline：回归面过大，收益不确定；
- 修改 `detection_ui` 多进程调度：不改善生产链路 CPU 指标。

## 验证

- 黄金基线 `golden_baseline.py compare --tolerance 1e-6`：9 个固定场景全部通过；
- `usb_view` 单元测试：57 passed；
- `benchmark_detection.py --workers 2`（aligned/mid，seed 0）：
  aligned 服务吞吐 28.72 → 31.45 Hz、单帧均值 67.94 → 61.98 ms；
  mid 服务吞吐 20.53 → 26.24 Hz、单帧均值 95.51 → 74.52 ms；
- `evaluate_vision.py --case aligned --case mid --seed 0`：各项指标与优化前完全一致；
- `handover_pick_place_demo`（headless）稳定段 60 s：`usb_stereo_detector`
  平均 CPU 70.37% → 48.82%，VmHWM 253,084 → 242,992 kB；
  `/clock` 491.8 Hz、`/cam_left/color` 4.996 Hz、`/target_face_big` 4.989 Hz；
- `check_sim_vision`（big_1 -X 侧面）：15 帧 single、`has_box=true`，
  面心 3.88 mm、法线 0.35°、箱心 2.92 mm，PASS，与优化前一致。

## 后果

- 检测链路 CPU 降低约 30%，内存峰值略降；
- 单帧 `recognize` 约 70~85 ms、`process_ms` 约 75~95 ms，5 Hz 节拍余量充足；
- 检测结果与基线逐字段一致（1e-6），任务层和下游消费者无需改动。