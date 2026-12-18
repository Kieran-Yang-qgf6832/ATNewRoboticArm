# vision_mode

## 用途

切换 usb_stereo 的**任务模式**：`handover`（交接区，只发 big + sky）或
`stack`（堆塔，只发 target_face_stack）。只调 `SetDetectionMode` 服务并清空
`BoxTargetStore` 与 `stack.full`，不产生机械臂运动，也不等待目标有效。

交接区可能只剩大地块或只剩天空块，堆塔满塔时 stack TF 本来就是 invalid；
因此本步骤不做 valid 门禁，后续 `box_look` / `box_pregrasp` 自己等待并报错。

## 字段

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `mode` | 是 | `handover` / `stack` |

旧的 `vision` step 继续负责 `ground` / `big_top` / `all` / `idle` 调试模式。

## 示例

```yaml
- {type: vision_mode, mode: stack}
- {type: box_look, frame: target_face_stack}
...
- {type: vision_mode, mode: handover}
- {type: handover_select, payloads: {big: big, sky: sky}}
```

## 失败信号

- `vision_mode: ...`：服务不可用或检测器拒绝该模式。
- 模式切换后目标仍 invalid：不属于本步骤错误，由后续 step 报出。

[返回 05 索引](../README.md)。
