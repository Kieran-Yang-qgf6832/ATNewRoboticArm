# handover_select

## 用途

六轴交接区每轮抓取前的**目标选择步骤**：从终端读取 `1`（大地块）/ `2`（天空块）/ `q`（退出），
把当前块种类、目标视觉帧写入 `TaskContext` 的共享黑板，供后续 `box_pregrasp`、`box_move`
（`frame: auto`）和 `place_back` 使用。

本步骤不产生机械臂运动，也不负责循环；循环由任务 YAML 顶层的 `loop` 配置驱动。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 `handover_select` |
| `payloads` | map | 否 | 空 | 块种类 → 负载名；如 `{big: big, sky: sky}`，名称须在 `payloads.yaml` 中 |
| `duration` | number ≥ 0 | 否 | 0 | 保留字段；本步骤不等待固定时长 |
| `tolerance` | number ≥ 0 | 否 | 0 | 保留字段；本步骤无运动 |

## 共享数据

| 键 | 类型 | 写入值 |
| --- | --- | --- |
| `handover.category` | string | `big` / `sky` |
| `handover.target_frame` | string | `target_face_big` / `target_face_sky` |
| `handover.quit` | bool | 输入 `q`、`quit`、`exit` 或终端 EOF 时置 `true` |
| 当前负载 | PayloadSpec | 选择 `1/2` 时按 `payloads[category]` 写入，供 `tool.suck` 继承 |

同时读取 `handover.big_done` / `handover.sky_done`：某类达到 2 层后拒绝继续选择该类。
层号由 `place_back` 在同一份共享数据中递增。

## 行为

1. 打印已完成层数与菜单；
2. 对非法输入提示重输；
3. 选中后写入 category 与 target_frame，返回成功；
4. `q` 只置退出标志；任务层在每步之后检查 `loop.until_flag`，不会继续执行本轮剩余抓取步骤。

## 依赖

- 必须放在 `handover_pick_place` 任务循环的第一步；
- 后续 `box_pregrasp` / `box_move` 使用 `frame: auto` 读取本步骤写的 `handover.target_frame`；
- 终端输入工厂由 `task_runner` 注入，无终端时步骤失败。

[返回 05 索引](../README.md)。