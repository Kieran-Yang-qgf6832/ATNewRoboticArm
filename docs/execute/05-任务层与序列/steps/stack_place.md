# stack_place

## 用途

堆塔循环的放置步骤：读取 `box_look` 缓存的 `target_face_stack` 的 `layer_key`，
从全局 `stack.layers` 取该层的 `offset` / `orientation` / `descend` / `retreat`，
执行 `box_move 到预备点 → 下降 → release → 抬起退让`。

`box_move` 使用缓存快照；抓取和搬运期间视觉继续更新也不会影响本次放置目标。

## 字段

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `duration` | 否 | box_move 到预备点的时长，默认 4.0 s |
| `tolerance` | 否 | 到位容差 |

放置参数在臂型全局配置的 `stack.layers`：

```yaml
stack:
  layers:
    0:
      offset: [0.0, 0.0, 0.45]
      descend: 0.10
      descend_duration: 4.0
      retreat: [0.0, 0.0, 0.10]
      retreat_duration: 2.0
    1:
      offset: [-0.183, -0.006, 0.275]
      orientation: [0.0, -0.7071, 0.0, 0.7071]
      ...
```

- `offset` / `orientation`：与 `box_move` 同义，由全局表提供；`stack_place` 不接受
  step 级 `offset`，需要临时调整时改 `stack.layers` 或改用 `box_move`；
- `descend`：释放前沿 -Z 的下降距离；
- `retreat`：释放后的基座系退让位移（默认 +Z 0.10 m）。

## 示例

```yaml
- {type: stack_place, duration: 4.0, tolerance: 0.02}
```

## 前置与失败信号

- 必须先 `box_look frame: target_face_stack`；没有缓存快照时失败。
- `stack.layers` 缺少当前 `layer_key` 时失败。
- `box_move` / 下降 / 释放 / 退让任一步失败即失败；控制器负载清除失败只告警。

[返回 05 索引](../README.md)。
