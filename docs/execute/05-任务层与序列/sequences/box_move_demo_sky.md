# box_move_demo_sky

## 用途
四轴 20cm 红蓝天块视觉抓块闭环。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false vision_display:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml target_kind:=sky_block task_sequence:=box_move_demo_sky
```

## 参数覆盖

| 参数 | 值 |
| --- | --- |
| `target_kind` | sky_block |
| `task_sequence` | box_move_demo_sky |
| `target_face_mode` | top |

## 步骤

以 `src/tasks/config/tasks_4dof.yaml` 的 `box_move_demo_sky` 为准（共 11 步）：

| # | type | 关键参数 |
| --- | --- | --- |
| 1 | `reset` | 无 |
| 2 | `joint_move` | above_box_way_sky, duration 2.0 |
| 3 | `wait` | 0.5 |
| 4 | `box_move` | duration 4.0, tolerance 0.06, offset [0,0,+0.10] |
| 5 | `cart_move` | offset [0,0,-0.12], duration 2.0 |
| 6 | `tool` | suck |
| 7 | `wait` | 0.5 |
| 8 | `joint_move` | above_box_end, duration 2.0 |
| 9 | `tool` | release |
| 10 | `wait` | 0.2 |
| 11 | `idel` | 无 |

`above_box_sky` 的 `joint_move` 已被注释掉：先用 `box_move` 在有效 TF 下走到顶面上方 10cm，再用 `cart_move` 保持当前姿态相对下降 12cm 到驻点，不再依赖视觉。

## 判据

- 通过：valid=true / DUAL / POS_BOX_TOP / box=0.2m；11 步无 sequence failed。
- 失败信号：只切场景未切 target_kind 或序列。

## 天块初始摆放范围

2026-12-07 数值扫描结论。**只算机械臂可达性，不考虑相机视野**；目标是天块初始摆放的基座系 x/y 区域，不是释放落点。

### 口径与判定

- 天块：20cm 见方，中心 z=0.1、顶面 z=0.2，绕 z 45°（`scene_vision_skyblock.xml`）。
- 抓取链路：`box_move` 驻点 link4 z=0.4165（顶面 +0.1165+0.10），`cart_move` 下降 0.12 后 link4 z=0.2965。
- IK：按控制器实际行为——`XZAxis2DTaskMapping::error_map` 不按 `pose_mode` 置零指向行，`MODE_POSITION_ONLY` 下工具轴目标仍照抄起点 `above_box_way_sky`（n=[-0.7026, 0, -0.7116]）。单种子从 `q_start=[0.045030, 0.439474, 0, 1.185430]` 迭代，关节限位 joint1[-0.5,2.6] / joint2[0,5.2] / joint3,4[±4.5]，收敛判据 1mm。
- 判据：上述两段 IK 都收敛 + 吸盘尖到块心 y 偏差 ≤0.06m（沿用 `box_move` 容差）+ 吸盘尖落在 20cm 顶面内（45° 后 x/y 半宽 0.1414m）。

### 结果

保守内接矩形（可直接用于摆放）：

```
x ∈ [-0.730, -0.010] m   宽 0.72 m
y ∈ [-0.030, +0.080] m   宽 0.11 m
面积 0.0792 m²
```

可行域网格图（`x: -1.00..+0.20` 每列 0.02m，`y: +0.20..-0.20` 每行 0.02m）：

```
+0.08 ..............####################################...........
+0.06 ..............####################################...........
+0.04 ..............####################################...........
+0.02 ..............####################################...........
+0.00 ..............####################################...........
-0.02 ..............####################################...........
```

### 关键事实

- 吸盘尖相对块心 **x 恒偏 -0.0819m、y 恒为 +0.0274m**（4dof `xz_axis2d` 让出 y，link4 y 由运动学定）。
- `cart_move` 终点吸盘尖 z=0.2136m，顶面 0.20m，压入 1.4cm。
- x 下界 -0.73：x=-0.74 时 `box_move` 残差 7.4mm；x 上界 -0.01：x=0.00 时 `box_move` 收敛但 `cart_move` 残差 5.5mm。
- **严格欧氏 6cm 判据可行点为 0**：x 恒定偏 8.19cm 已超过 6cm。8.19cm 仍在 20cm 顶面内（半宽 0.1414m），物理上能吸住，但偏离块心。根因是 `box_move_tool_axis: false` 不硬判工具轴，起点 `above_box_way_sky` 是 45° 斜向。
- 从 `q_start` 单种子 IK 到垂直工具轴残差过大（x=-0.5 时约 3.9cm），这正是 YAML 里 `above_box_sky` 被注释、改用 `above_box_way_sky` 的原因。

复现方法：pinocchio 4.1.0 从 `model_4dof/robotic_arm.urdf` 建模型，scipy `least_squares` 单种子求 4 维 `[link4.x, link4.z, yaw, pitch]`，对 x/y 网格逐点验证两段 IK 与吸盘尖落点。

[返回 05 索引](../README.md)。
