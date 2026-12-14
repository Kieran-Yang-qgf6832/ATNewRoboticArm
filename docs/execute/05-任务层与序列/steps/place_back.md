# place_back

## 用途

六轴交接区抓取后的**后方放置步骤**：从共享黑板读取当前块种类和该类已放置层数，
按 `places` 配置选出放置上方关节点与下降距离，执行：

```
joint_move 到 above 关节点
→ cart_move 沿 -Z 下降 descend
→ tool release
→ joint_move 回 above（回撤）
→ joint_move 回任务 points 的 ready
```

成功后把该类已放置层数加一。抓取后的抬升由任务层单独的 `cart_move` 步骤负责，
本步骤不包含抓取、吸附或抬升。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 `place_back` |
| `duration` | number ≥ 0 | 否 | 8.0 s | 到 above 与回撤的关节空间运动时长 |
| `tolerance` | number > 0 | 否 | 0.05 rad | 关节到位容差；安全上限 0.05 |
| `places` | map | 是 | 无 | 块种类 → 按层号排列的 `{above, descend}` 列表 |

`places` 示例：

```yaml
- type: place_back
  duration: 8.0
  tolerance: 0.05
  places:
    big:
      - {above: [2.735808504, -0.601507483, 1.593379615, -2.460323902, 0.388644775], descend: 0.050}
      - {above: [2.331566265, -0.018868396, 0.650291266, -2.400228008, -0.016954803], descend: 0.061}
    sky:
      - {above: [3.061980082, -0.119906596, 1.595186730, -1.369328501, -0.017081992], descend: 0.10}
      - {above: [3.061958182, -0.145752927, 1.157522632, -1.781160686, -0.017087747], descend: 0.10}
```

## 共享数据

| 键 | 方向 | 说明 |
| --- | --- | --- |
| `handover.category` | 读 | `big` / `sky`，由 `handover_select` 写入 |
| `handover.big_done` | 读写 | 大地块已放置层数；成功后 +1 |
| `handover.sky_done` | 读写 | 天空块已放置层数；成功后 +1 |

`places[category][done]` 越界、类别未配置、缺少任务 `points.ready` 或工具释放失败时步骤失败，
层数不增加；任务层按 `loop.on_error` 执行 release/idel/回 ready 后继续下一轮。

## 限制

- `above` 关节点仍来自仿真专用 joint5 ±1.2 / joint4 ±2.5 模型，仅用于仿真；
- 放置高度等于 `above` 关节点再沿基座系 -Z 下降 `descend`，与旧高层步骤的放置路径一致；
- `descend` 是标量米制距离，不使用笛卡尔目标点，避免低位的 joint4 限位问题。

[返回 05 索引](../README.md)。