# skyblock

## 用途
20cm 红蓝双拼天块识别与抓块。

## 命令

```bash
# 双面（原场景）
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false vision_display:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml target_kind:=sky_block task_sequence:=box_move_demo_sky
# 单面（箱体正对相机，只看到一个红蓝完整面）
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false vision_display:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock_single_face.xml target_kind:=sky_block target_face_mode:=top task_sequence:=reset_then_joint
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `target_kind` | sky_block |
| `dual_color` | true |
| `secondary_h_low/high` | 95/135 |
| `secondary_s_low` | 180 |
| `dual_color_min_ratio` | 0.15 |
| `square_size_mm` | 200 |
| `box_size_x/y/z_mm` | 200 |
| `min_area` | 120 |
| `plane_min_points` | 200 |
| `single_face_max_reprojection_px` | 5.0（0 = 不限制） |

## 通过判据

- 双面场景：valid=true / DUAL / POS_BOX_TOP / box=0.2m；序列无 failed。
- 单面场景：valid=true / SINGLE / POS_BOX_TOP / has_box=true / box=0.2m。

## 失败信号

- 背景并入次色 mask；只切场景未切 target_kind/序列。
- 单面时 PnP 重投影超门禁：`has_box=false`、top 模式失效。
