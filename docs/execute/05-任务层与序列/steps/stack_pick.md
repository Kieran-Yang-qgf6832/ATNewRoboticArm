# stack_pick

## 用途

堆塔循环的抓取步骤：读取 `box_look` 缓存的 `target_face_stack` 的 `layer_key`，
按层从任务 YAML 的 `places` 表选源块抓取点，执行
`joint_move above → joint_move grasp → 负载 → suck → 抬升 → 搬运点`。

层号来自堆塔目标（即将放置的层）：

| layer_key | 含义 | 源块 |
| ---: | --- | --- |
| 0 | 往绿心放第一层 | 大地块 |
| 1 | 往底层大块顶放第二层 | 大地块 |
| 2 | 往中层大块顶放第三层 | 天空块 |

## 字段

| 字段 | 必填 | 说明 |
| --- | --- | --- |
| `places` | 是 | `"0"` / `"1"` / `"2"` 三层各自的抓取配置 |
| `duration` | 否 | above 关节运动时长（秒），默认 6.0；grasp 固定 3.0 |
| `tolerance` | 否 | 到位容差 |

`places["<layer>"][0]` 支持：

- `above`：上方关节点（关节数维）；
- `grasp`：抓取关节点（关节数维）；
- `transfer`：吸住后去往的搬运/预备关节点（可选，关节数维）；
- `payload`：`big` / `sky`，对应 `payloads.yaml`；
- `lift`：吸住后沿 +Z 抬升距离（米）。

## 示例

```yaml
- type: stack_pick
  duration: 6.0
  places:
    "0":
      - {above: [0.30, 0.38, -0.95, 1.86, -0.017],
         grasp: [0.30, 0.35, -1.19, 1.64, -0.017],
         transfer: [0.305, -0.167, 1.002, -1.915, -0.018],
         payload: big, lift: 0.10}
    "1": [...]
    "2": [...]
```

## 前置与失败信号

- 必须先 `box_look frame: target_face_stack`；没有缓存快照时失败。
- `layer_key` 非法（<0 或 >2）或缺少对应 `places` 键时失败。
- `payload` 不在 `payloads.yaml` 时失败。
- 关节运动失败、吸盘服务不可用时失败。

[返回 05 索引](../README.md)。
