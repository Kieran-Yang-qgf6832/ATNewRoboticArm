# pick_back_place_front

## 用途

六轴「后抓前放」演示任务：关节空间顶抓后方 `pick_big`，跨区搬运到前方
`place_big` 上方，视觉精定位后侧立放在顶面，最后回全零直立。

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
  - idel
  - reset
  - idel
```

关键点：

- **后方块无视觉**：`pick_big` 在相机背后，抓取靠固化 IK 关节点
  `pick_above`（工具尖端 z=0.45）与 `pick_grasp`（工具尖端 z=0.35）；
- **放置目标提前缓存**：`box_look` 在搬运前读取并缓存 `target_face_big`（place_big 顶面），
  避免搬运中的 `pick_big` 进入视野后抢占视觉排序；
- **视觉精定位 + 侧立放置**：`box_move` 用缓存顶面 + `offset: [-0.175, 0.1085, 0.275]`
  与自定义姿态 `orientation: [0, -0.7071, 0, 0.7071]`（工具轴 +x、块侧立），
  把工具尖端送到“块底距顶面约 10 cm”的释放点；最后 `cart_move -z 0.095` 下放；
- **y 偏置 0.1085 m**：5 轴腕部无法控制绕工具轴滚转，块相对工具轴固定偏转约 29°，
  释放后会绕接触边翻倒；实测该翻倒使块心沿 -y 确定性移动约 10.45 cm，偏移量用于
  补偿翻倒后的落点，使最终块心回到 place_big 中心附近；
- **负载**：`tool suck` 上写 `payload: big`，吸住期间按 0.3 kg 计算，release 清零；
- **收尾**：`cart_move` 结束后先 `idel` 再 `reset`（控制器离开 `cart_traj` 后才允许 reset），
  最后 `idel` 保持。

## 命令

```bash
ros2 launch launch_pack pick_back_place_front_sim.launch.py
# 无界面
ros2 launch launch_pack pick_back_place_front_sim.launch.py headless:=true
# 只起场景，不跑任务
ros2 launch launch_pack pick_back_place_front_sim.launch.py run_task:=false
```

`task_runner` 默认常驻；可重跑时用（需先把场景恢复初始状态，例如重启 launch）：

```bash
ros2 param set /task_runner task_sequence pick_back_place_front
```

## 预期现象

- `box_look: cached frame 'target_face_big' ... face [0.751 0.196 0.350]`；
- `weld ATTACHED 'suction_weld_pick_big'`；
- `box_move: frame 'target_face_big' ... orientation custom`；
- `task 'pick_back_place_front' finished`；
- `/grasp_block_state/free_joint_states` 中 `pick_big` 最终约
  `(0.75, 0.20, 0.525)`，姿态为侧立、面接触；
- 机械臂最终回到 `reset_joint_pos=[0,0,0,0,0]` 并保持 `idel`。

## 限制

- 仅仿真（`robotic_arm_sim_pregrasp` 放宽限位模型）；
- 侧立放置的翻倒落点为仿真确定性结果，依赖当前块尺寸、摩擦与场景布局；
  换场景后需要重新标定 `offset` 的 y 分量；
- `joint_move` 到 `pick_above` / `place_coarse` 会打印约 0.027–0.030 rad 的残差告警
  （超过 0.02 rad 的告警阈，但 `joint_move` 仅告警不判失败），最终位置由后续
  `cart_move` / `box_move` 校正。

## 相关

- 设计与取舍 [ADR 2026-12-16/2230 六轴后抓前放任务与视觉预缓存](../../../adr/2026-12-16/2230-六轴后抓前放任务与视觉预缓存.md)
- 场景说明 [六轴后抓前放场景](../../六轴后抓前放场景.md)

[返回 05 索引](../README.md)。