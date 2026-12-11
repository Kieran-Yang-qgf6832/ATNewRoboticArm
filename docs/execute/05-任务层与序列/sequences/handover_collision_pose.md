# handover_collision_pose

## 用途

六轴交接区侧抓目标的**无碰撞到位测试**，与
[handover_grasp_probe](handover_grasp_probe.md) 的区别：

- `handover_grasp_probe` 使用标准 `robotic_arm.urdf` + 标准场景，物块参与
  碰撞，是预期失败的可达性探针；
- `handover_collision_pose` 使用 wide 限位与无碰撞场景，验证 `box_move`
  能否真正走到目标位形，并使用 `minus_z` 工具轴。

## 固定资产

| 项 | 值 | 说明 |
| --- | --- | --- |
| 控制器 URDF | `robotic_arm_sim_wide.urdf` | joint5 ±0.8；实机 ±0.4 仍不可达 |
| MuJoCo 场景 | `scene_vision_stereo_wide.xml` | `big_*`/`sky_*` 物块不参与碰撞 |
| 工具轴 | `minus_z` | 实际末端执行器在 link6 -z 侧 |
| 视觉目标 | `target_face_big` | `usb_stereo` 近侧大地块 |
| 任务配置 | `tasks.yaml` | 含 `handover_minus_z_pregrasp` |

`handover_minus_z_pregrasp` 是目标前约 18 mm 的粗定位点，由
`ik_solve --tool-axis minus_z` 离线求得。序列先关节空间走到该点，再由
`box_move` 做短距离位置 + 工具轴修正，避开旋转向量在 ±π 附近的插值。

## 运行

```bash
# 默认 headless、无 RViz/预览窗口、录 bag、跑完退出
ros2 launch launch_pack handover_collision_sim.launch.py

# 需要 MuJoCo/RViz/检测预览窗口时
ros2 launch launch_pack handover_collision_sim.launch.py \
  headless:=false show_rviz:=true vision_display:=true
```

序列为 `reset → joint_move ready → joint_move handover_minus_z_pregrasp →
box_move → cart_move [0.2, 0, 0] → idel`，共约 20 s。

> 第 5 步 `cart_move` 是 2026-12-11 追加的测试段：`+x` 方向指向箱体内部，
> wide 场景物块不参与碰撞所以能执行；如果本意是退让，应改成 `-0.2`。
> 实测该段从 `x=0.287` 到 `0.487`，残差 11 mm，只告警（tolerance 5 mm）。

## 验收

- 退出码 0，`sequence 'handover_collision_pose' finished`。
- 日志没有 `joint5 is outside its model limit`；反馈 effort 不应出现
  ±100 N·m 的逐帧饱和翻转。
- `box_move` 位置误差和工具轴误差均应为毫米/度级。2026-12-11 的 minus_z
  实测：`position error 2.2~2.3 mm`、`tool-axis 0.37~0.38 deg`。
- bag 中 joint5 应保持在 wide `±0.8` 内；验收运行
  `arm_sim_20261211-203338` 的 joint5 最大 0.728 rad。
- 追加的 `cart_move` 段可能出现 `residual position error 0.011 m (tolerance
  0.005)` 的 WARN，不改变任务退出码。

## 失败排查

| 现象 | 原因 / 处理 |
| --- | --- |
| `joint5 is outside its model limit`，反馈 effort ±100 跳变 | 用了标准 `robotic_arm.urdf` / `scene_vision_stereo.xml`；改用专用 launch 的 wide 资产 |
| `joint_move` 到 pregrasp 残差约 0.014 rad | 略高于 0.01 告警阈值但未判失败；只影响粗定位，随后由 box_move 修正 |
| `box_move` 在 π 附近翻到 joint5 负分支 / QACC unstable | 确认 SLERP 路点（6 段、7 点）仍在；否则退回两点轨迹会重现 |
| 换布局/箱体后位置差变大 | `handover_minus_z_pregrasp` 是按当前目标离线求的，需要重算 |

## 约束

- 本序列只用于 wide 仿真。实机 joint5 ±0.4，pregrasp 需要约 0.728 rad、
  目标解约 0.682 rad，实机上不可达。
- 六轴 profile 已改为 `minus_z`，其他基于旧 `plus_z` 的 `box_move` 粗定位点
  需要重测，不能沿用旧残差基线。

设计与取舍见
[ADR 2026-12-11/2035](../../../adr/2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)；
wide 入口背景见
[changelog 2026-12-11/1933](../../../changelog/2026-12-11/1933-handover宽限位一条龙.md)。

[返回 05 索引](../README.md)。