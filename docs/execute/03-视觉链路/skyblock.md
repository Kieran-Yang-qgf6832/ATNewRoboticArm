# skyblock

## 用途
20cm 红蓝双拼天块识别与抓块。

## 命令

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py headless:=true show_rviz:=false vision_display:=false mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml target_kind:=sky_block task_sequence:=box_move_demo_sky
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

## 通过判据

- valid=true / DUAL / POS_BOX_TOP / box=0.2m；序列无 failed。

## 失败信号

- 背景并入次色 mask；只切场景未切 target_kind/序列。
