# pick_back_place_front

## 用途

六轴绿色中心堆塔循环（2026-12-18 改版）：

1. `vision_mode stack` 切堆塔模式，只发 `target_face_stack`；
2. `box_look` 缓存当前塔顶/绿心目标（带 layer_key）；
3. `stack_pick` 按 layer_key 抓源块（0/1 大地块，2 天空块）；
4. `stack_place` 按全局 `stack.layers[layer_key]` 放置并释放；
5. 循环直到 `box_look` 读到 `stack-full`，`stack.full` 置位后正常结束。

不再按固定三层写死 `vision start/switch` 与三套 offset；层数由视觉塔顶决定。

## 任务编排

```yaml
loop:
  until_flag: stack.full
steps:
- {type: vision_mode, mode: stack}
- {type: box_look, frame: target_face_stack}
- type: stack_pick
  duration: 6.0
  places:
    "0": [{above: [...], grasp: [...], transfer: [...], payload: big, lift: 0.10}]
    "1": [{above: [...], grasp: [...], transfer: [...], payload: big, lift: 0.10}]
    "2": [{above: [...], grasp: [...], transfer: [...], payload: sky, lift: 0.10}]
- {type: stack_place, duration: 4.0, tolerance: 0.02}
- {type: wait, duration: 0.5}
post_steps:
- {type: vision, action: stop}
- {type: idel}
- {type: reset}
- {type: idel}
```

关键点：

- **layer_key**：0=往绿心放第一层，1=往底层大块顶放第二层，2=往中层大块顶放第三层；
  `stack_place` 用它从 `config/6dof/global.yaml` 的 `stack.layers` 取
  `offset / orientation / descend / retreat`。
- **抓取表**：`stack_pick` 的 `places` 放在任务 YAML（场景摆位绑定）；`above/grasp`
  沿用原 `place_above/place_grasp`、`pick_above/pick_grasp`、`sky_above/sky_grasp`
  的关节角。
- **视觉预缓存**：`box_look` 在抓块前缓存塔顶，搬运/放置只用缓存；视觉不会把
  机械臂上的块当成新一层。
- **新鲜度**：`box_look` 只接受 stamp 不早于本步开始的 stack TF，避免换层时读到
  放置前的旧塔顶。
- **满塔**：检测器在最高塔成员是天空块时发 `valid=false` + `issues=['stack-full']`；
  `box_look` 置 `stack.full` 并返回成功，循环正常退出；收尾由 `post_steps`
  执行 `vision stop → idel → reset → idel`。塔顶天空块高度由点云实测给出
  （约 0.8 m），stack 模式会绕过 `simple_scene` 并优先红面找回，见
  [usb_stereo 天空块高度](../../03-视觉链路/usb_stereo.md)。
- **超层**：塔内大地块超过两层时发 `stack-overflow`，`box_look` 按错误处理。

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

- `vision_mode -> stack; cleared cached target snapshot`；
- `box_look: cached frame 'target_face_stack' (layer 0)`，面心约绿心；
- `stack_pick: layer 0, moving above pick point` → `suck` → `lift`；
- `stack_place: layer 0, approach via offset [...]`；
- 下一轮 `box_look` 的 layer 依次变为 1、2；
- 满塔后 `box_look: stack-full; stacking loop will stop`，任务正常结束；
- 2026-12-19 headless 仿真：第四轮 `box_look` 读到 `stack-full`，循环
  `3 success, 0 failure` 退出；固定三层旧数据（2026-12-17）仅作历史参考。

## 限制

- 仅仿真（`robotic_arm_sim_pregrasp` 放宽限位模型）；实机未验证。
- 侧放落点依赖当前块尺寸、摩擦、初始 yaw 与抓取点；换场景后必须重新用 FK
  检查 link6 yaw 并重标 `offset`。
- 新循环已在 2026-12-19 headless 仿真通过（三层 + `stack-full` 退出）；
  放置精度、实机行为与长时间重复运行仍需复测。
- 本机其他项目的 `/joint_states` 残留发布（wheel joints）会污染 TF，运行建议
  使用独立 `ROS_DOMAIN_ID`。

## 相关

- 场景说明 [六轴后抓前放场景](../../六轴后抓前放场景.md)
- 设计取舍 [ADR 2026-12-18/1500](../../../adr/2026-12-18/1500-视觉交接与堆塔双模式.md)、
  [ADR 2026-12-17/2130](../../../adr/2026-12-17/2130-绿色中心视觉引导三层堆塔.md)、
  [ADR 2026-12-19/1405](../../../adr/2026-12-19/1405-天空块实测高度与堆塔找回顺序.md)
- step 文档 [vision_mode](../steps/vision_mode.md)、[stack_pick](../steps/stack_pick.md)、
  [stack_place](../steps/stack_place.md)

[返回 05 索引](../README.md)。
