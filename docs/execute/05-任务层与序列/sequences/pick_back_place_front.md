# pick_back_place_front

## 用途

六轴绿色中心三层堆塔演示：

1. 关节空间顶抓后方 `place_big`，用绿色中心视觉（`target_face_ground`）做顶抓顶放，
   形成底层；
2. 关节空间顶抓后方 `pick_big`，视觉定位底层顶面（`target_face_big_top`）后
   侧立放置，形成中层；
3. 关节空间顶抓后方 `sky`，视觉定位中层顶面后侧立放置，形成顶层；
4. `vision stop` 清空检测模式与任务缓存，`reset` 回全零直立。

## 任务编排

```yaml
steps:
  - reset
  - {type: vision, action: start, mode: ground, timeout: 5.0}
  - {type: box_look, frame: target_face_ground}
  - {type: joint_move, to: place_above, ...}
  - {type: joint_move, to: place_grasp, ...}
  - {type: tool, action: suck, payload: big}
  - {type: wait, duration: 0.5}
  - {type: cart_move, offset: [0, 0, 0.10], ...}
  - {type: joint_move, to: place_coarse_top, ...}
  - {type: box_move, frame: target_face_ground, offset: [0, 0, 0.45], ...}
  - {type: cart_move, offset: [0, 0, -0.10], duration: 4.0, ...}
  - {type: tool, action: release}
  - {type: cart_move, offset: [0, 0, 0.10], ...}
  - {type: vision, action: switch, mode: big_top, timeout: 5.0}
  - {type: box_look, frame: target_face_big_top}
  - {type: joint_move, to: pick_above, ...}
  - {type: joint_move, to: pick_grasp, ...}
  - {type: tool, action: suck, payload: big}
  - {type: wait, duration: 0.5}
  - {type: cart_move, offset: [0, 0, 0.10], ...}
  - {type: joint_move, to: place_coarse, ...}
  - {type: box_move, frame: target_face_big_top,
     offset: [-0.183, -0.006, 0.275],
     orientation: [0, -0.7071067811865476, 0, 0.7071067811865476], ...}
  - {type: cart_move, offset: [0, 0, -0.10], ...}
  - {type: tool, action: release}
  - {type: cart_move, offset: [-0.10, 0, 0], ...}
  - {type: box_look, frame: target_face_big_top}
  - {type: joint_move, to: sky_above, ...}
  - {type: joint_move, to: sky_grasp, ...}
  - {type: tool, action: suck, payload: sky}
  - {type: wait, duration: 0.5}
  - {type: joint_move, to: sky_above, ...}
  - {type: wait, duration: 1.0}
  - {type: joint_move, to: sky_place_coarse, ...}
  - {type: box_move, frame: target_face_big_top,
     offset: [-0.100, 0.015, 0.150],
     orientation: [0, -0.7071067811865476, 0, 0.7071067811865476], ...}
  - {type: cart_move, offset: [0, 0, 0.10], duration: 2.0, ...}
  - {type: cart_move, offset: [0, 0, -0.145], duration: 4.0, ...}
  - {type: tool, action: release}
  - {type: vision, action: stop}
  - {type: idel}
  - {type: reset}
  - {type: idel}
```

关键点：

- **第一层视觉目标**：`vision start(ground)` 后用 `box_look` 缓存
  `target_face_ground`；`box_move` 使用 `use_cached_snapshot: true`、工具 -z、
  `offset [0,0,0.45]`（工具尖端在绿框上方 0.45 m = 块顶面 0.35 + 抬升 0.10），
  再 `cart_move -z 0.10` 落到绿框，释放后块心 0.175 m。
- **第二/三层视觉目标**：`vision switch(big_top)`（第二层）后 `box_look`
  缓存 `target_face_big_top`；第三层直接再 `box_look`。每次 `box_look` 后目标
  都会随视觉选择更新（第二层为底层 `place_big` 顶面，第三层为中层
  `pick_big` 顶面）。
- **侧立放置**：第二/三层均用 `orientation [0,-0.7071,0,0.7071]`（工具轴水平），
  `tool_offset 0.039`；offset 的 x/z 按块心相对 link6 的几何偏移反算，
  y 由视觉面心微调。第二层下压 `-0.10 m`；第三层 `box_move` 到 0.85 m 后先
  `cart_move +z 0.10` 抬到 0.95 m，再 `cart_move -z 0.145 / 4 s` 缓缓下降，
  以 0.805 m 保持位留出释放间隙。
- **放置保持**：本场景 overlay 启用 `activate_hold_on_release`，`tool release`
  按当前位姿激活 `hold_weld_*`，避免侧放块在后续运动/换层时滑移；结尾
  `reset` 时 hold weld 释放，块落到支撑面。
- **抓取点**：`place_above/place_grasp` 工具尖端 z=0.45/0.35、`pick_above/pick_grasp`
  0.45/0.35、`sky_above/sky_grasp` 0.30/0.20；均为 5D IK 关节角，工具 -z。
  场景三块初始 yaw 与各自抓取位 link6 yaw 对齐（见 ADR 2130），保证侧放后
  块面水平/竖直。
- **负载**：第一/二层 `payload: big`（0.3 kg），第三层 `payload: sky`（0.2 kg），
  release 后清零；引用 `config/6dof/payloads.yaml`。
- **收尾**：`vision stop` 切 idle 并清空 `BoxTargetStore`；`idel` 后再 `reset`。

## 命令

```bash
# 建议隔离 ROS 域，避免其他项目残留的 /joint_states 干扰 TF
ROS_DOMAIN_ID=77 ros2 launch launch_pack pick_back_place_front_sim.launch.py
# 无界面
ROS_DOMAIN_ID=77 ros2 launch launch_pack pick_back_place_front_sim.launch.py headless:=true
# 只起场景，不跑任务
ROS_DOMAIN_ID=77 ros2 launch launch_pack pick_back_place_front_sim.launch.py run_task:=false
```

`task_runner` 默认常驻；可重跑时用（需先把场景恢复初始状态，例如重启 launch）：

```bash
ros2 param set /task_runner task_sequence pick_back_place_front
```

## 预期现象

- `vision: action=start mode=ground; frame 'target_face_ground' consecutive 3 frames valid`；
- `detection mode switched to ground`；
- `box_look: cached frame 'target_face_ground' ... face [0.755 0.201 0.000]`；
- `weld ATTACHED 'suction_weld_place_big'`；第一层 `box_move` 误差约 0.004 m；
- `hold weld ACTIVE 'hold_weld_place_big'`；
- `vision: action=switch mode=big_top`，`box_look` 缓存
  `target_face_big_top ... face [0.755 0.20 0.350]`；
- `weld ATTACHED 'suction_weld_pick_big'`；第二层 `box_move` 误差约 0.012 m；
- `hold weld ACTIVE 'hold_weld_pick_big'`；
- 第三层 `box_look` 缓存中层顶面 `[~0.75 ~0.20 0.700]`，`box_move` 误差约 0.001 m；
- 第三层 `cart_move +z 0.10` → 0.950 m，再 `cart_move -z 0.145 / 4 s` → 0.805 m；
- `hold weld ACTIVE 'hold_weld_sky'`；
- `vision: detection mode -> idle; cleared cached target snapshot`；
- `task 'pick_back_place_front' finished`；
- `/grasp_block_state/free_joint_states` 最终（2026-12-17 实测）：
  `place_big (0.7540, 0.2014, 0.1744)`、`pick_big (0.7477, 0.2008, 0.5243)`、
  `sky (0.7504, 0.2155, 0.8094)`；水平偏差 4.2 / 2.4 / 15.5 mm，
  高度偏差 0.6 / 0.7 / 9.4 mm；
- 机械臂 `reset` 后关节约 `[-0.0099, 0.0014, -0.0006, 0.0014, 0.0000]` rad 并保持 `idel`。

## 限制

- 仅仿真（`robotic_arm_sim_pregrasp` 放宽限位模型）；实机未验证。
- 侧放落点依赖当前块尺寸、摩擦、初始 yaw 与抓取点；换场景后必须重新用 FK
 检查 link6 yaw 并重标 `offset`。五轴模型无独立工具滚转，块面水平依赖初始
  yaw 对齐。
- `joint_move` 到 `sky_place_coarse` 会打印约 0.04 rad 的残差告警（超过 0.02 rad
  告警阈，但步骤仅告警不判失败），后续 `box_move` 会校正。
- 第三层释放后直接由 `reset` 把机械臂移开；未单独加 `cart_move` 抬离，因为该
  姿态下的 +z/-x 短距退离在控制器里可能被判不可达。
- 本机其他项目的 `/joint_states` 残留发布（wheel joints）会污染 TF，运行建议
  使用独立 `ROS_DOMAIN_ID`。

## 相关

- 场景说明 [六轴后抓前放场景](../../六轴后抓前放场景.md)
- 设计取舍 [ADR 2026-12-16/2230](../../../adr/2026-12-16/2230-六轴后抓前放任务与视觉预缓存.md)、
  [ADR 2026-12-17/1700](../../../adr/2026-12-17/1700-六轴后抓前放两级堆塔与顶面视觉.md)、
  [ADR 2026-12-17/2130](../../../adr/2026-12-17/2130-绿色中心视觉引导三层堆塔.md)
- 缺陷 [O50 侧放滚转与块初始偏航不匹配致顶层倾斜](../../../bugs/2026-12-17/2110-侧放滚转与块初始偏航不匹配致顶层倾斜.md)

[返回 05 索引](../README.md)。