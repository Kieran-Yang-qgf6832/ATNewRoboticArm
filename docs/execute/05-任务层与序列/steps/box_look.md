# box_look

## 用途

读取一帧视觉目标面并写入 `BoxTargetStore` 缓存，**不产生任何运动**。

用于「搬运前先锁定目标」：当被搬运的块会在后续动作中进入相机视野并抢占
`select_by_order` 的优先级时，先缓存目标，后续 `box_move` 用
`use_cached_snapshot: true` 复用该快照。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 box_look |
| `duration` | number | 否 | 0 | 不使用；仅为与其他 step 字段统一而允许 |
| `tolerance` | number ≥ 0 | 否 | 0 | 不使用 |
| `frame` | string | 否 | 由 `box_move.frame` 决定 | 视觉目标帧名 |

## 行为

1. 按 `frame` 调用 `BoxTargetResolver::acquire`，等待一帧 `valid=true`、时间戳新鲜，
   且 **stamp 不早于本步开始**的 `TargetFace` 与 TF；换层后不会读到放置前的旧目标；
2. 把面心位姿、四元数、`layer_key` 与 `issues` 写入 `BoxTargetStore`；
3. 打印 `box_look: cached frame '<frame>' (age ..., layer N) ... face [x y z]`；
4. 后续 `box_move` 写 `use_cached_snapshot: true` 时直接 `peek` 该快照，跳过 `max_age`
   重读与漂移检查；
5. 若目标 `valid=false` 且 `issues` 含 `stack-full`：置 `stack.full`、返回成功，
   供 `loop.until_flag: stack.full` 正常退出；含 `stack-overflow` 时按错误返回。

## 判据

- 通过：在 `box_move.target_timeout` 内取得有效目标并缓存；或读到 `stack-full` 正常结束；
- 失败：目标无效/过期、stamp 早于本步开始、帧名不符、TF 不可用、`stack-overflow`。

## 示例

```yaml
- {type: box_look, frame: target_face_big}
- {type: box_move, frame: target_face_big, use_cached_snapshot: true, duration: 2.0, tolerance: 0.01}
```

堆塔循环：

```yaml
loop:
  until_flag: stack.full
steps:
- {type: box_look, frame: target_face_stack}
- {type: stack_pick}
- {type: stack_place}
```

## 设计原因

`usb_stereo` 的排序规则为「近组（x < zone_x）优先、组内 z 高优先」；搬运中的块进入
相机视野后会排在静止的放置目标之前。`box_look` 把放置目标提前固化为视觉快照，
从根源上避免“放置时看到的是被搬块而不是放置基座”。

[返回 05 索引](../README.md)。