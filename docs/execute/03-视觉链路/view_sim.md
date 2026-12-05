# view_sim

## 用途
MuJoCo 相机 TF + 检测节点。

## 命令

```bash
ros2 launch launch_pack arm_controller_test_sim.launch.py mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision.xml
ros2 launch view view_sim.launch.py
```


## 参数

| 参数 | 常用值 |
| --- | --- |
| `scene_path` | 与仿真同一个 MJCF |
| `target_kind` | red_cube / sky_block |
| `target_face_mode` | frontal / top |
| `display` | true |

## 通过判据

- 发布 base_link→vision_camera_link 与 optical 帧；TF 来自 MJCF。

## 失败信号

- MJCF 用 euler/axisangle/zaxis；use_sim_time=true；image_qos=sensor。
