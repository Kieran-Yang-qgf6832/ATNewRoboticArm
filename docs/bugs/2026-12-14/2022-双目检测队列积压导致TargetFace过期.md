# 双目检测队列积压导致 TargetFace 过期

- 日期：2026-12-14 20:22
- 严重度：高（`handover_pick_place` 的 `box_pregrasp` 5 s 超时，抓取链路不可用）
- 状态：已修（pytest 6 项 + headless 端到端 1 success）
- 相关：[O38 r1 单帧周期超过 box_move 新鲜度](../2026-12-05/2021-r1单帧周期超过box_move新鲜度.md)、
  [usb_stereo 说明](../../execute/03-视觉链路/usb_stereo.md)

## 现象

2026-12-14 20:22 运行 `HEADLESS=false ros2 run launch_pack handover_pick_place_demo`，
终端输入 `1` 选择大地块后：

```
box_pregrasp: no valid target in frame 'target_face_big' within 5.00 s
(last state: TargetFace stamp age 2.268 s exceeds max_age 0.500 s
(check use_sim_time)); check the detector, the frame name and use_sim_time
```

`view.log` 显示 `usb_stereo_detector`、两个 `camera_tf_broadcaster` 均已启动，
双目标定加载成功，`no-intrinsics` 随后恢复；`sim.log` 显示两台相机以 15 Hz
正常发布 `/cam_left/color`、`/cam_right/color` 与 `camera_info`。视觉不是没启动。

## 根因

1. `detector.py` 用 `ApproximateTimeSynchronizer` 订阅左右目图像，QoS depth 10、
   同步队列 10；相机以 15 Hz 推图，但 `detection_rate_hz` 只有 2 Hz，检测回调
   处理速度低于到图速度，队列持续积压，处理的始终是队列头最旧的帧。
2. `stamp_from_image: true` 时检测器跳过自身的 `max_stamp_age_s: 1.0` 检查
   （`detector.py` 原 `_on_pair`），积压旧帧的时间戳被原样发布。
3. 任务层 `box_move.max_age` 为 0.5 s（`src/tasks/config/6dof/global.yaml:29`），
   2.268 s 的旧目标被 `BoxTargetResolver` 判为过期（`src/tasks/modules/box_target.cpp:104-113`）。

离线基准：`recognize` warmup 后单帧约 0.09–0.13 s，识别本身不慢；2.268 s 是排队时间。
2 Hz 限频本身也与 `max_age=0.5` 临界：即使零延迟，目标年龄峰值就有 0.5 s。

改成最新帧缓存后复测，`frame_age_s` 已为 0，但 `process_ms` 仍为 1.6–2.7 s。
进一步用真实相机图做 cProfile，热点是 `merge_blue_groups`：

- 默认蓝色 HSV 下限 `(100,70,40)` 把仿真相机背景（实测 S≈73）也算成蓝色；
- 蓝色 mask 从约 4.3k 像素涨到 31.4k，`merge_blue_groups` 产生约 1.7 万次
  cKDTree 查询，单帧耗时约 2 s；
- 把蓝色 S 下限提到 100 后，当前场景识别结果不变（`big,big,sky`），
  单帧 `recognize` 回到约 0.06 s。

## 修复

- 新增 `view/usb_stereo/latest_pair.py` 的 `LatestStereoPairBuffer`：左右目订阅回调
  只覆盖保存最新帧，5 Hz 定时器取当前最新一对处理；处理期间新帧只更新缓存，不排队。
- 图像订阅 QoS 改为 depth 1；`detection_rate_hz` 默认从 2.0 提到 5.0。
- 左右目时间差超过 `max_frame_skew_ms`、帧龄超限或零时间戳时只累计
  `dropped_pairs`，不发布 `TargetFace`，保留上一条有效目标由任务层 `max_age` 自然过期。
- `detector.yaml` 设置 `blue_ranges: '[[[100, 100, 40], [135, 255, 255]]]'`，
  把背景从蓝色 mask 中排除，消除 `merge_blue_groups` 的 2 s 热点。
- `/usb_stereo/detections` 增加 `frame_age_s`、`dropped_pairs`、`process_ms`、
  `decode_ms`、`tf_ms`、`recognize_ms` 诊断字段。
- `handover_pick_place_demo.sh` 增加 `VISION_DISPLAY` 环境变量（默认 false），
  可同时打开 MuJoCo 与检测预览。

## 验证

- `test_latest_pair.py` 6 项通过：正常覆盖、重复取帧、左右帧差超限、帧龄超限、
  零时间戳、处理期间更新。
- `view/usb_stereo/test` 21 项通过；`test_scene` 1 项失败是当前场景 baseline
  的既有问题（本例未改动 `usb_view` 识别算法）。
- `usb_view` 测试 57 项通过。
- headless 端到端：`handover_pick_place` 输入 `1`，`box_pregrasp` 读到
  `target age 0.324 s`（<0.5 s），IK 命中、`box_move` 收敛、`place_back` 完成，
  最终 `loop finished: 1 success, 0 failure`。
- 运行期 `/usb_stereo/detections`：`frame_age_s=0.0`、`process_ms≈67–86 ms`
  （`recognize_ms≈62–79 ms`）、`/target_face_big` 约 4.7–4.9 Hz。