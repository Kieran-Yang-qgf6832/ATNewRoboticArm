# view_sim

## 用途
MuJoCo 相机 TF + `red_quad_detector` / `r1_block_detector` / `usb_stereo_detector`，用 `detector:=` 选择算法。

## 命令

```bash
ros2 launch launch_pack arm_controller_test_sim.launch.py mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision.xml
ros2 launch view view_sim.launch.py
```

单面场景（只看到一个完整面，验证单面反推箱体）：

```bash
# 35cm 红箱
ros2 launch view view_sim.launch.py \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_single_face.xml \
  target_kind:=red_cube target_face_mode:=top
# 20cm 红蓝天块
ros2 launch view view_sim.launch.py \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock_single_face.xml \
  target_kind:=sky_block target_face_mode:=top
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `scene_path` | 与仿真同一个 MJCF |
| `camera_name` | vision_camera（必须与 MJCF 一致） |
| `target_kind` | red_cube / sky_block（仅 red_quad / r1_block；usb_stereo 同时发 big/sky 两路） |
| `target_face_mode` | frontal / top |
| `detector` | red_quad（默认）/ r1_block / usb_stereo（双目，详见 [usb_stereo.md](usb_stereo.md)） |
| `usb_calibration_file` | 默认 `share/view/config/usb_stereo/stereo_calibration_sim.json`；空字符串 = CameraInfo+TF |
| `single_face_max_reprojection_px` | 5.0（0 = 不限制） |
| `display` | true |

相机可以定义在场景直接写出的 worldbody 里，也可以定义在被 `<include>` 的机械臂
文件里（眼在手上场景就是后者）。相机 TF 由 `view/camera_tf_broadcaster` 的
`source:=mjcf` 发布：它递归解析 include，并从相机所在的父 body 决定父帧：
worldbody → `base_link`，link4 body → `link4`。帧名与实机统一为
`camera_link` / `camera_color_optical_frame`。`detector:=usb_stereo` 时由同一个
`camera_tf_broadcaster_stereo` 发布 `cam_left`/`cam_right` 两组静态 TF。

## 通过判据

- 发布“相机父帧→camera_link→camera_color_optical_frame”的 TF；数值来自 MJCF。
- 固定场景父帧是 `base_link`；眼在手上场景是 `link4`，世界坐标由
  `base_link→link4` 的动态 TF 补上。
- 单面场景：`mode=single`、`has_box=true`、`position_source=POS_BOX_TOP`。

## 失败信号

- MJCF 用 euler/axisangle/zaxis；找不到 `camera_name`；use_sim_time=true；image_qos=sensor。
- 单面 PnP 重投影超过 `single_face_max_reprojection_px` → `has_box=false`，top 模式 `valid=false`。
