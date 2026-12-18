# handover_pick_place

## 用途

六轴交接区抓取-搬运-堆叠演示序列。任务 YAML 使用**任务级 loop**，
每轮先选择目标，再把块抓到并放到后方；循环、失败恢复和层数统计都在 task 层完成，
不再由单个复合 step 内部实现。

## 任务编排

```yaml
loop:
  until_flag: handover.quit
  on_error:
    continue: true
    steps:
      - {type: tool, action: release}
      - {type: idel}
      - {type: joint_move, to: ready, duration: 6.0, tolerance: 0.05}
steps:
  - vision_mode（mode: handover）
  - handover_select（payloads: {big: big, sky: sky}）
  - box_pregrasp（frame: auto）
  - box_move（frame: auto, use_cached_snapshot: true）
  - tool: suck（继承 select 写入的负载）
  - wait 0.5 s
  - cart_move +Z 0.10 m
  - place_back
post_steps:
  - {type: vision, action: stop}
  - {type: idel}
```

- `vision_mode handover`：切检测器到交接区模式，只发布 `target_face_big` 与
  `target_face_sky`；大地块固定 layered（底层顶面、上层朝基座侧面），天空块顶面；
- `handover_select`：终端 `1/2/q`，把 `handover.category`、`handover.target_frame`、
  退出标志和对应负载写入共享黑板（`payloads` 引用 `6dof/payloads.yaml` 的 big/sky）；
- `tool: suck` 成功后把当前负载写入控制器的 `payload` 参数，`place_back` 的 release
  成功后清零；负载前馈覆盖抓取后的 wait/cart/joint/place 全部运动；
- `box_pregrasp` / `box_move`：`frame: auto` 从共享黑板读取当前目标帧；
  `box_move` 设置 `use_cached_snapshot: true`，直接复用 pregrasp 的视觉快照，
  避免目标被手臂遮挡后重新等待新帧；
- `place_back`：按 `handover.category` + 该类已放置层数选 `places`，
  到上方点后沿 -Z 下降到放置位、release、回 above、回 `ready`；
- 单轮失败：任务层执行 `loop.on_error.steps`（release → idel → 回 ready），
  失败轮不增加层数，继续下一轮；
- `q`：`handover_select` 置 `handover.quit`，任务层在每步后检查并立即退出，不会多抓一块；
- 退出后 `post_steps` 执行 `vision stop` + `idel`，把检测器切回 idle。

## 前置

```bash
./build.sh --packages-select mujoco_ros2_control_plugins tasks arm_model launch_pack view
```

需要场景 `scene_vision_stereo_grasp.xml`、overlay
`ros2_controller_vision_grasp_6dof.yaml` 与 `usb_stereo` 检测；负载参数见
[13-负载配置与动力学补偿](../../13-负载配置与动力学补偿.md)。

## 命令

一键交互（推荐）：

```bash
ros2 run launch_pack handover_pick_place_demo
# 打开 MuJoCo 窗口：
HEADLESS=false ros2 run launch_pack handover_pick_place_demo
# 同时打开检测预览窗口：
HEADLESS=false VISION_DISPLAY=true ros2 run launch_pack handover_pick_place_demo
```

手动三终端备份与预期日志见 [六轴交接区抓块堆叠演示](../../六轴交接区抓块堆叠演示.md)。

## 预期现象

- 终端出现 `[handover] 请选择目标：1=大地块 2=天空块 q=退出`；
- 视觉目标帧有效，`box_pregrasp` 打印目标与 IK 命中；
- `box_move` 打印 `box_move: frame 'target_face_*'`，并使用 `box_pregrasp` 缓存快照；
- `place_back` 打印 `place_back: category 'big' layer 1 (descend ...)`；
- 吸附日志 `weld ATTACHED`，释放日志 `weld RELEASED (free fall)`；
- 释放后块自由落体，最终位置由重力与碰撞决定；`place_anchor` / `hold_weld_*` 仅保留为场景静态元素；
- 验证时可观察 `/grasp_block_state/free_joint_states` 中块落地后的位置与堆叠；
- `q` 后任务层打印 `loop finished: N success, M failure`，退出码 0。

## 限制

- 仅仿真：joint5 ±1.2 / joint4 ±2.5 放宽模型，实机不可达；
- 大地块按“上层块侧面 → 底层块顶面”抓同一柱两块；实机 joint5 ±0.4 下不可达；
- 天空块第二次尝试远侧 `sky_1` 可能 IK 失败，失败会回菜单且不计层；
- `hold_weld_*`（当前 release 不激活）与“搬运期间关闭被吸块碰撞”是仿真演示辅助，后续上实机需替换；
- 块释放后自由落体，第二层不保证落在第一层块上，落点完全由物理决定。

设计理由见 [ADR 2026-12-14/1200 任务层循环与放置步骤拆分](../../../adr/2026-12-14/1200-任务层循环与放置步骤拆分.md)；
放置释放语义见 [ADR 2026-12-14/2224 放置释放改为自由落体](../../../adr/2026-12-14/2224-放置释放改为自由落体.md)。

[返回 05 索引](../README.md)。