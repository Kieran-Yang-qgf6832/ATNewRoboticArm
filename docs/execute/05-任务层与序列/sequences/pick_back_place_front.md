# pick_back_place_front

## 用途

六轴「后抓前放」两级堆塔演示任务：关节空间顶抓后方 `pick_big`，跨区搬运到前方
`place_big` 顶面侧立放置；再关节空间顶抓后方天空块 `sky`，视觉定位 `pick_big`
顶面后侧立放置，形成 `place_big` 底层 / `pick_big` 中层 / `sky` 顶层三级塔，最后回全零直立。

## 任务编排

```yaml
steps:
  - reset
  - {type: box_look, frame: target_face_big}
  - {type: joint_move, to: pick_above, duration: 5.0, tolerance: 0.02}
  - {type: joint_move, to: pick_grasp, duration: 3.0, tolerance: 0.02}
  - {type: tool, action: suck, payload: big}
  - {type: wait, duration: 0.5}
  - {type: cart_move, offset: [0.0, 0.0, 0.10], duration: 2.0, tolerance: 0.01}
  - {type: joint_move, to: place_coarse, duration: 6.0, tolerance: 0.02}
  - {type: box_move, frame: target_face_big, use_cached_snapshot: true, ...}
  - {type: cart_move, offset: [0.0, 0.0, -0.095], duration: 2.0, tolerance: 0.01}
  - {type: tool, action: release}
  - {type: cart_move, offset: [-0.10, 0.0, 0.0], duration: 2.0, tolerance: 0.02}
  - {type: box_look, frame: target_face_big_top}
  - {type: joint_move, to: sky_above, duration: 6.0, tolerance: 0.02}
  - {type: joint_move, to: sky_grasp, duration: 3.0, tolerance: 0.02}
  - {type: tool, action: suck, payload: sky}
  - {type: wait, duration: 0.5}
  - {type: joint_move, to: sky_above, duration: 3.0, tolerance: 0.02}
  - {type: wait, duration: 1.0}
  - {type: joint_move, to: sky_place_coarse, duration: 6.0, tolerance: 0.02}
  - {type: box_move, frame: target_face_big_top, use_cached_snapshot: true, ...}
  - {type: cart_move, offset: [0.0, 0.0, -0.05], duration: 2.0, tolerance: 0.01}
  - {type: tool, action: release}
  - {type: cart_move, offset: [0.0, 0.0, 0.10], duration: 2.0, tolerance: 0.02}
  - idel
  - reset
  - idel
```

关键点：

- **后方块无视觉**：`pick_big` / `sky` 在相机背后，抓取靠固化 IK 关节点；
  `pick_above`/`pick_grasp` 工具尖端 z=0.45/0.35，`sky_above`/`sky_grasp`
  工具尖端 z≈0.26/0.20（工具轴朝下）。
- **放置目标提前缓存**：第一级搬运前 `box_look` 缓存 `target_face_big`（place_big
  顶面），避免搬运中的 `pick_big` 进入视野后抢占视觉排序；第二级放置前
  `box_look` 缓存 `target_face_big_top`（此时 `selected['big']` 为中层 `pick_big`）。
- **`target_face_big_top` 语义**：对同一次识别选中的大地块始终发布顶面
  （`POS_BOX_TOP`、法线 +Z），与层数无关；`target_face_big` 的 layered 规则保持不变
  （中层发侧面）。
- **侧立放置**：两级都用自定义姿态 `orientation: [0, -0.7071, 0, 0.7071]`
  （工具轴水平、块侧立）。第一级 `box_move` offset `[-0.175, 0.1085, 0.275]` +
  `cart_move -z 0.095`；第二级 offset `[-0.05, -0.053, 0.15]` +
  `cart_move -z 0.05`。y 分量补偿释放后的翻倒/滑移，落点为仿真确定性结果。
- **天空块侧立高度**：0.2×0.2×0.2 的块侧立后高 0.2 m，顶层块心约 0.80 m
  （平放方案为 0.75 m）；这是“工具轴水平、侧面放块”的固有结果。
- **负载**：第一级 `tool suck` 写 `payload: big`（0.3 kg），第二级写
  `payload: sky`（0.2 kg），release 后清零；均引用 `config/6dof/payloads.yaml`。
- **收尾**：`cart_move` 结束后先 `idel` 再 `reset`（控制器离开 `cart_traj` 后才允许
  reset），最后 `idel` 保持。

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

- `box_look: cached frame 'target_face_big' ... face [0.751 0.196 0.350]`；
- `weld ATTACHED 'suction_weld_pick_big'`；
- `box_move: frame 'target_face_big' ... orientation custom`，位置误差 ≤0.01 m；
- `box_look: cached frame 'target_face_big_top' ... face [0.755 0.223 0.700]`；
- `weld ATTACHED 'suction_weld_sky' (distance=0.139 m)`；
- `box_move: frame 'target_face_big_top' ... orientation custom`，位置误差 ≤0.01 m；
- `task 'pick_back_place_front' finished`；
- `/grasp_block_state/free_joint_states` 最终：`place_big` 约
  `(0.7500, 0.2003, 0.1744)`、`pick_big` 约 `(0.7525, 0.2016, 0.5244)`、
  `sky` 约 `(0.7563, 0.2175, 0.7994)`，三块均侧立、面接触；
- 机械臂最终回到 `reset_joint_pos=[0,0,0,0,0]` 并保持 `idel`。
- 2026-12-17 实测：两级 `box_move` 位置误差 0.0040 m / 0.0026 m。

## 限制

- 仅仿真（`robotic_arm_sim_pregrasp` 放宽限位模型）；
- 侧立放置的落点为仿真确定性结果，依赖当前块尺寸、摩擦与场景布局；
  换场景后需要重新标定 `offset` 的 y 分量；
- `joint_move` 到 `sky_grasp` 会打印约 0.03–0.08 rad 的残差告警（超过 0.02 rad 的
  告警阈，但 `joint_move` 仅告警不判失败），后续由 `box_move` 校正；
- 本机其他项目的 `/joint_states` 残留发布（wheel joints）会污染 TF，
  运行建议使用独立 `ROS_DOMAIN_ID`。

## 相关

- 设计与取舍 [ADR 2026-12-16/2230 六轴后抓前放任务与视觉预缓存](../../../adr/2026-12-16/2230-六轴后抓前放任务与视觉预缓存.md)
- 两级堆塔与顶面视觉 [ADR 2026-12-17/1700](../../../adr/2026-12-17/1700-六轴后抓前放两级堆塔与顶面视觉.md)
- 场景说明 [六轴后抓前放场景](../../六轴后抓前放场景.md)

[返回 05 索引](../README.md)。