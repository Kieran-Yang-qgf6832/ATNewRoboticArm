# vision

## 用途

切换 usb_stereo 检测器的**旧调试/发布模式**（`ground` / `big_top` / `all` / `idle`），
并等待目标帧连续有效，不产生机械臂运动。
交接区/堆塔任务模式请用 [vision_mode](vision_mode.md)，它负责 `handover` / `stack`。

## 字段

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `action` | 是 | `start` / `switch` / `stop` |
| `mode` | start/switch 必填 | `ground` / `big_top` / `all`；stop 只允许空或 `idle` |
| `timeout` | 否 | 等待连续 3 帧有效的超时（秒），默认 5.0 |

`start` 与 `switch` 行为相同（切换模式并等待目标）；两者都调用检测器的
`set_detection_mode` 服务：

- `ground` → 等待 `target_face_ground`；
- `big_top` → 等待 `target_face_big_top`；
- `all` → 等待 `target_face_big`。

连续帧以 `TargetFace.header.stamp` 变化计数，同一帧重复读取不累计。

## 示例

```yaml
- {type: vision, action: start, mode: ground, timeout: 5.0}
- {type: box_look, frame: target_face_ground}
...
- {type: vision, action: switch, mode: big_top, timeout: 5.0}
- {type: box_look, frame: target_face_big_top}
...
- {type: vision, action: stop}
```

## 前置与失败信号

- 检测器必须提供 `/usb_stereo_detector/set_detection_mode`（参数
  `detection_mode_service` 可改）；服务不可用或拒绝模式时步骤失败。
- `no 3 consecutive valid targets in frame '...' within 5 s`：目标未发布、
  `valid=false` 或模式未切换成功；检查 detector 日志与 `/usb_stereo/detections`。
- `vision` 不做 TF 新鲜度检查；后续 `box_look` / `box_move` 仍按 `max_age`
  检查 TF。

[返回 05 索引](../README.md)。