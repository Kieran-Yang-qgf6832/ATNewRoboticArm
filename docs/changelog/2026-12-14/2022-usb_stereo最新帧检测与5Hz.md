# usb_stereo 最新帧检测与 5 Hz

## 变化

- `view/usb_stereo/detector.py`：图像输入从 `ApproximateTimeSynchronizer` 队列改为
  `LatestStereoPairBuffer` 最新帧缓存，5 Hz 定时器取当前最新左右目对处理；
  处理慢时中间帧直接丢弃，不再积压。
- 新增 `view/usb_stereo/latest_pair.py` 纯逻辑模块与 `test_latest_pair.py` 单测。
- `detector.yaml`：`detection_rate_hz` 默认 2.0 → 5.0；新增
  `blue_ranges: '[[[100, 100, 40], [135, 255, 255]]]'`，排除被默认阈值误判为
  蓝色的背景点（该误判会让 `merge_blue_groups` 单帧耗时约 2 s）。
- `/usb_stereo/detections` JSON 增加 `frame_age_s`、`dropped_pairs`、`process_ms`、
  `decode_ms`、`tf_ms`、`recognize_ms`。
- `handover_pick_place_demo.sh`：新增 `VISION_DISPLAY` 环境变量（默认 false），
  用于同时打开检测预览窗口。

## 兼容性

- 检测器话题、`TargetFace` 契约与 `box_move.max_age` 不变；
- 实机 `stamp_from_image=false` 仍按节点时钟做帧龄检查；
- 丢帧不发布 `TargetFace`，不再因左右目短暂错位发布 `valid=false`。

## 验证

- `test_latest_pair.py` 6 项通过；
- `handover_pick_place` headless 端到端：输入 `1` 后 `box_pregrasp` 读到
  `target age 0.324 s`，`box_move` 与 `place_back` 完成，`loop finished: 1 success, 0 failure`；
- `/usb_stereo/detections` 实测 `frame_age_s=0.0`、`process_ms≈67–86 ms`，
  `/target_face_big` 约 4.7–4.9 Hz。