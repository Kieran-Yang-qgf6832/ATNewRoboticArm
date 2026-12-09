# view

## 用途
实机相机 + `red_quad_detector` / `r1_block_detector` / `usb_stereo_detector`，用 `detector:=` 选择算法。

## 命令

```bash
ros2 launch view view.launch.py
ros2 launch view view.launch.py detector:=r1_block
ros2 launch view view.launch.py detector:=r1_block camera_only:=true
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
| `detector` | red_quad（默认）/ r1_block / usb_stereo（详见 [usb_stereo.md](usb_stereo.md)） |
| `camera_only` | false（r1_block 纯预览） |
| `camera_pitch_deg` | 35.0（r1_block camera_only 俯角） |
| `camera_roi` | 空（r1_block 可选识别区域） |
| `camera_tf_source` | manual（默认）/ handeye / none |
| `arm_type` | `6dof`；选择 `arm_controller/config/arms/<arm_type>.yaml` |
| `extrinsics_file` | 留空时按 `arm_type` 读臂型配置的 `camera` 段 |
| `calib_file` | 留空则按 `handeye_name` 查找 `.ros/easy_handeye2/<name>.calib` |
| `target_face_mode` | frontal/top |

## 通过判据

- /target_face 有 valid 消息；TF 同 stamp。
- 单面时 `has_box=true`：箱心由 `square_size_mm` 作已知边长反推；top 模式可直接发布顶面。
- `red_quad` 的 frontal/top 任一模式，只要 tracker 持有可用样本（含失锁 0.2s 内的续播），
  就同时发布 `target_face` TF；TF 与消息的 stamp、父帧、子帧完全一致。
- `pose.orientation` 的 +Z 恒为 `-normal`：垂直当前发布面、指向箱内。frontal 的当前面
  可以是最正对相机的侧面（此时 +Z 水平），不要求是顶面；top 的当前面是反算顶面。
- 不发 TF 的例外只有三种：`publish_target=false`、`camera_axis!=optical`、彩色帧无父帧
  且无兜底。此时只发 `valid=false` 消息。

## 失败信号

- 父帧非 optical；top 缺 world→相机 TF；`camera_tf_source` 指向的外参/标定文件缺失。
- 单面 PnP 重投影超过 `single_face_max_reprojection_px` → `has_box=false`。
