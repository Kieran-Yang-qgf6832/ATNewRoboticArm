# 六轴交接区近/远侧场景与 5D 抓取验收

## 场景与相机参数

- 交接区中心：`(0.750, 0.000)`，机械臂 `base_link` 固定在原点。
- 相机光心：`(0.100, -0.700, 0.400)`，注视 `(0.750, 0.000, 0.20)`，基线 6 cm、800×462、fovy 90°。
- 布局：4+2 每侧一个大地块柱（2 层）+ 一个天空块；天空块独立成堆、最多 2 层；其余 case 保持块数，按每柱最多 3 层自动分柱并均分到近/远两侧。
- 验收：离线识别 + 5D tool_axis IK（位置 ≤5 mm、工具轴 ≤5°）+ MuJoCo 连杆碰撞；link1~link5 必须避开目标块自身，只允许 link6 工具接触；baseline 近侧全部物块必须通过，其余 case 如实报告。

## 10 场景结果

| case | 召回 | 位置均值 | yaw 均值 | 近侧 5D | 视觉判据 | 结论 |
| --- | ---: | ---: | ---: | ---: | --- | --- |
| baseline | 100% | 4.2 mm | 5.1° | 0/3 | PASS | 视觉 PASS / 抓取 FAIL |
| few | 100% | 3.1 mm | 5.0° | 0/2 | PASS | 视觉 PASS / 抓取 FAIL |
| many | 53% | 22.3 mm | 7.7° | 0/8 | FAIL | FAIL（视觉+抓取） |
| mid | 78% | 8.1 mm | 7.0° | 0/5 | FAIL | FAIL（视觉+抓取） |
| offset10 | 100% | 6.3 mm | 3.6° | 0/3 | PASS | 视觉 PASS / 抓取 FAIL |
| sky_edge | 71% | 25.6 mm | 9.5° | 0/4 | FAIL | FAIL（视觉+抓取） |
| stack_offset | 100% | 8.3 mm | 4.0° | 0/3 | PASS | 视觉 PASS / 抓取 FAIL |
| three_layers | 100% | 6.6 mm | 4.3° | 0/4 | PASS | 视觉 PASS / 抓取 FAIL |
| yaw15 | 100% | 9.9 mm | 3.3° | 0/3 | PASS | 视觉 PASS / 抓取 FAIL |
| yaw_offset | 100% | 10.1 mm | 4.5° | 0/3 | PASS | 视觉 PASS / 抓取 FAIL |

## baseline 近侧逐块抓取

| 物块 | 抓取面 | 面内偏移 | 位置残差 | 工具轴残差 | 目标块间隙 | 其它块间隙 | 结果 |
| --- | --- | --- | ---: | ---: | ---: | ---: | --- |
| big_0 | - | - | - | - | - | - | FAIL（目标块碰撞 9；IK 失败 36） |
| big_1 | - | - | - | - | - | - | FAIL（目标块碰撞 16；IK 失败 29） |
| sky_0 | - | - | - | - | - | - | FAIL（目标块碰撞 6；IK 失败 39） |

> 下层块按柱自顶向下验收：计算下层块时，同柱上方块视为已移除；其余柱仍参与碰撞。

## 失败与限制

- baseline 近侧 0/3：IK 位置可达，但 link3~link5 与目标块穿插 0.09~0.19 m；5D 首版漏检目标块导致过误判。
- `mid 6+3`：识别召回 78%，主要受三层柱/密集堆叠遮挡；近侧 5D 0/5。
- `many 10+5`：识别召回 53%，近侧 5D 0/8；两柱+天空块在 1 m 交接区内过密。
- `sky_edge`：识别召回 71%，天空块贴边导致红蓝半块可见比例失衡；近侧 5D 0/4。
- 任务层 `handover_grasp_probe` 复现近侧抓块阻塞：接近段 joint3 残差约 0.19 rad，抓取段轨迹被忽略并退出 1。
- baseline 远侧柱/天空块 5D IK 失败（位置可达但姿态/碰撞不满足），本轮硬门槛只要求近侧。
- 自碰撞沿用 MJCF 的 `<contact><exclude>` 配置，不作为硬判据；连杆与物块碰撞用 MuJoCo 几何距离检查。
- ROS baseline 复核：天空块顶面 5.02mm / 0° PASS；大块可见面 FAIL，原因是 `check_sim_vision` 面标签与检测器“最正对相机面”不一致（观测箱心 3.65mm、边长正确）。
- 离线矩阵仍为主验收链路；ROS 大块面标签问题属于检查工具残留，不影响离线识别与 5D 抓取结论。

## 复现命令

```bash
python3 src/view/scripts/generate_stereo_scenes.py --out-dir src/arm_model/model
python3 src/view/scripts/check_stereo_scenes.py \
  --report src/view/out/stereo_scenes_report_5d.json
python3 src/view/scripts/summarize_stereo_report.py
```
