# view_sim

## 用途
MuJoCo 相机 TF + 检测节点。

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
| `target_kind` | red_cube / sky_block |
| `target_face_mode` | frontal / top |
| `single_face_max_reprojection_px` | 5.0（0 = 不限制） |
| `display` | true |

## 通过判据

- 发布 base_link→vision_camera_link 与 optical 帧；TF 来自 MJCF。
- 单面场景：`mode=single`、`has_box=true`、`position_source=POS_BOX_TOP`。

## 失败信号

- MJCF 用 euler/axisangle/zaxis；use_sim_time=true；image_qos=sensor。
- 单面 PnP 重投影超过 `single_face_max_reprojection_px` → `has_box=false`，top 模式 `valid=false`。
