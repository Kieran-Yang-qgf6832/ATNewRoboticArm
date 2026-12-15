# usb_stereo 检测算法等价重构降 CPU

## 变化

- `src/view/usb_view/usb_view/vision/detection.py`：`Detection` 增加懒加载
  `visible_pixels`，复用可见像素计数，避免多处 `mask.sum()` 全图求和。
- `src/view/usb_view/usb_view/vision/clustering.py`：
  `merge_blue_groups` 预计算蓝点、按簇缓存 `cKDTree` 并用包围盒下界剪枝；
  `segment_by_color` 改为 stable `argsort` + `searchsorted` 分组。
- `src/view/usb_view/usb_view/vision/pipeline.py`：标签遍历同样改为向量化分组；
  可见像素判断改用 `det.visible_pixels`。
- `src/view/usb_view/usb_view/vision/stereo.py`：SGBM ROI 包围盒改用
  `cv2.boundingRect`；掩码合并改用 `np.bitwise_or`。
- `src/view/usb_view/usb_view/vision/pose.py`：RANSAC 复用固定初态 RNG，
  `make_quaternion` 用半角三角直接计算。
- `src/view/usb_view/usb_view/real_camera.py`：恒等标定映射跳过 `cv2.remap`
  （仿真标定即恒等，输出逐像素一致）。
- `src/view/view/usb_stereo/detector.py`：检测节点调用 `cv2.setNumThreads(1)`，
  诊断 JSON 的 `visible_pixels` 使用缓存值。
- `src/view/usb_view/scripts/benchmark_detection.py`：新增 `--workers` 参数
  （0=按场景自适应），便于单机限制检测子进程数。

## 背景

`handover_pick_place_demo`（headless）中 `usb_stereo_detector` 64~74% CPU，
是最大的可优化进程。本次按 profiling 热点做等价重构，不改变检测结果、
SGBM 参数、5 Hz 检测节拍和 `TargetFace`/topic/launch 契约。

## 验证

- `golden_baseline.py compare --tolerance 1e-6`：9 个场景全部通过；
- `PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/`：57 passed；
- `benchmark_detection.py --case aligned --case mid --frames 60 --seeds 0
  --mode both --workers 2`：aligned 服务吞吐 28.72 → 31.45 Hz，
  mid 20.53 → 26.24 Hz；
- `evaluate_vision.py --case aligned --case mid --seed 0`：指标与优化前一致；
- `handover_pick_place_demo`（headless）稳定段 60 s：检测进程平均 CPU
  70.37% → 48.82%，VmHWM 253,084 → 242,992 kB，`/target_face_big` 4.989 Hz；
- `check_sim_vision`：15 帧 single、`has_box=true`，面心 3.88 mm、
  法线 0.35°、箱心 2.92 mm，PASS。

## 兼容性

- `TargetFace` 消息、topic/frame 名、launch 参数、5 Hz 检测节拍不变；
- `detection_ui` 进程调度不变，`vision` 库优化对 UI/benchmark 自然共享；
- `benchmark_detection.py` 的 `--workers 0` 保持原自适应行为。