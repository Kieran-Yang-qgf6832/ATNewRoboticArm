# view

## 用途
实机 RealSense + red_quad_detector。

## 命令

```bash
ros2 launch view view.launch.py
ros2 launch view view.launch.py start_camera:=false
ros2 launch view view.launch.py target_face_mode:=top
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `rgb_profile` | 848x480x30 |
| `align_depth` | true |
| `h_low/h_high` | 170/10 |
| `s_low/s_high` | 100/255 |
| `v_low/v_high` | 70/255 |
| `square_size_mm` | 350 |
| `dual_color` | false |
| `single_face_max_reprojection_px` | 5.0（0 = 不限制） |
| `publish_camera_tf` | true |
| `target_face_mode` | frontal/top |

## 通过判据

- /target_face 有 valid 消息；TF 同 stamp。
- 单面时 `has_box=true`：箱心由 `square_size_mm` 作已知边长反推；top 模式可直接发布顶面。

## 失败信号

- 父帧非 optical；top 缺 world→相机 TF；publish_camera_tf 与 handeye 抢 TF。
- 单面 PnP 重投影超过 `single_face_max_reprojection_px` → `has_box=false`。
