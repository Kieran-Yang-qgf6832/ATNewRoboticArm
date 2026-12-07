# r1_block

## 用途

`view/view/r1_block/` 下的 RGB-D 分面检测器，可执行文件 `r1_block_detector`，
作为 `/target_face` 的另一个生产者（`detector:=r1_block`）。
它输出 `robot_msgs/TargetFace` 与同名 `target_face` 动态 TF，位姿在相机光学系、
顶面中心 + `+Z=-normal` 语义，`position_source=POS_BOX_TOP`。

> 几何前提：r1 的 sky/earth 路径强制至少两个可见面（顶面 + 侧面），相机必须能看到
> 顶面。4dof 的水平侧视场景请继续用默认 `red_quad`。

## 仿真：眼在手上天块闭环

```bash
ros2 launch launch_pack arm_task_vision_sim.launch.py \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_eye_in_hand_skyblock.xml \
  tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml \
  task_sequence:=box_move_eih_sky \
  detector:=r1_block target_kind:=sky_block \
  headless:=true show_rviz:=false vision_display:=false \
  record_bag:=false exit_when_idle:=true
```

序列：`reset → joint_move eih_see_box → box_move → idel`，只做视觉移动闭环，
不吸附、不搬起。通过判据：

- `box_move: target age ... face [-0.752, 0, 0.200]`，面心与真值误差约 2mm；
- `box_move finished, position error 0.0417 m`（容差 0.06）。

只启动仿真视觉节点（不含任务层）：

```bash
ros2 launch view view_sim.launch.py \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_eye_in_hand_skyblock.xml \
  detector:=r1_block
```

`scene_path` 里的相机可以在被 include 的机械臂文件中（本场景就是），
launch 会递归解析 `include` 并从相机父 body 决定 TF 父帧；眼在手上时父帧是 `link4`。

## 数值验收

```bash
# 终端 1：摆到观察位姿并保持，不退出
ros2 launch launch_pack arm_task_vision_sim.launch.py \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_eye_in_hand_skyblock.xml \
  tasks_config:=$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml \
  task_sequence:=eih_observe detector:=r1_block target_kind:=sky_block \
  headless:=true show_rviz:=false vision_display:=false \
  record_bag:=false exit_when_idle:=false

# 终端 2：顶面真值 (-0.75, 0, 0.1)、边长 0.2、不绕 z
ros2 run view check_sim_vision --ros-args \
  -p parent_frame:=base_link -p samples:=3 -p target_kind:=top_face \
  -p box_center:=[-0.75, 0.0, 0.1] -p box_size:=0.2 -p box_yaw_deg:=0.0
```

当前结果：顶面心 1.42mm、法线 0.03°、箱心 4.59mm，mode=dual、`position_source=3`，PASS。

> `check_sim_vision` 的 `parent_frame` 默认取 `PARAMS['base_frame']`，当前
> `contracts.yaml` 是 `base_link`；除非改过契约，验收 r1 时不用再显式传。

## 实机

```bash
ros2 launch view view.launch.py detector:=r1_block
```

默认话题是 RealSense 的 `/camera/camera/*`；`world_frame` 默认 `base_link`（固定根，
不要填随臂运动的 `link4`）。相机链由 `view.launch.py` 的 `camera_tf_source` 统一提供：
`manual` 读 `arm_controller/config/arms/<arm_type>.yaml` 的 `camera` 段，`handeye` 读 `.calib`，
`none` 表示外部已有发布器。

## 预览 UI

检测叠加图发布在 `/r1/blocks/preview`，UI 是独立的 `r1_block_preview` 节点。
检测节点只有在该话题有订阅者时才发预览图（`publish_preview` 默认 true）。

**实机一键预览**（RealSense + camera_only 检测 + OpenCV 窗口）：

```bash
ros2 launch view view.launch.py detector:=r1_block camera_only:=true
# 已经起了 RealSense 时
ros2 launch view view.launch.py detector:=r1_block camera_only:=true start_camera:=false
```

`camera_only=true` 走只出预览、不发布 TargetFace/TF 的链路，**不要与主检测器
`r1_block_detector` 同时启动**；`camera_pitch_deg` 按实际镜头俯角填（默认 35°）。
相机和测试区固定时可用 `camera_roi:=120,100,400,280` 缩小处理区域
（左上角 X、左上角 Y、宽、高，单位像素），给待识别物块的顶面和侧面留出余量。

预览中青色 `TOP?` 表示该拟合面是最接近向上的候选面，但法向与 up 偏差超过 25°；
这种帧不会发布天块目标，可据此判断相机俯角或观察位姿是否合适。

**只开窗口**（主检测器或仿真已经在跑时，另开终端）：

```bash
ros2 run view r1_block_preview
```

窗口名 `R1 Block Detection`，`q` 或 `Esc` 退出。headless 仿真没有 `DISPLAY` 时，
用 rqt 看图：

```bash
ros2 run rqt_image_view rqt_image_view
# 在窗口里选 /r1/blocks/preview
```

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `detector` | `red_quad` | `red_quad` / `r1_block` |
| `world_frame` | `base_link` | 世界“上”的参考帧，必须是固定根 |
| `child_frame_id` | `target_face` | 目标 TF 子帧 |
| `target_topic` | `target_face` | TargetFace 话题 |
| `publish_target` | true | 发布 TargetFace + TF |
| `publish_pose_array` | false | 旧 `/r1/blocks/{sky,earth}` 诊断输出 |
| `publish_preview` | true | 发布 `/r1/blocks/preview` |
| `camera_only` | false | 只出预览、不发布 TargetFace/TF |
| `camera_pitch_deg` | 35.0 | camera_only 预览的镜头俯角（度） |
| `camera_roi` | 空 | 可选识别区域 `x,y,width,height`（像素），内参原点同步平移 |
| `max_input_age` | 0.35 | 彩色/深度帧龄上限（秒）；`stamp_from_image=true` 时跳过 |
| `stamp_from_image` | false | 仿真图像是仿真时间、节点是墙钟，仿真必须 true |
| `image_qos` | `sensor` | 仿真 CameraPlugin 用 `reliable` |

检测参数在 `config/r1_block/vision.yaml`；ROS 参数默认值在
`config/r1_block/block_pick.yaml`，`view.launch.py` / `view_sim.launch.py`
先加载它，再用 launch 参数覆盖话题/帧名/开关。

## 失败信号

| issue | 含义 |
| --- | --- |
| `tf-missing` | `world_frame→彩色光学帧` 查不到；检查相机 TF 链 |
| `no-target` | 点云/分面/尺寸/双色/顶面约束未通过；看节点日志的物块与边界原因 |
| `valid=false` 且无 `tf-missing` | 目标不存在或抓取约束失败 |

`TargetFace stamp age ... exceeds max_age`：r1 单帧约 1~2s，任务层
`box_move.max_age` 已放宽到 1.5s；若进一步提速应同步收回。

## 已知限制

- 只用于顶面可见场景；4dof 水平侧视用 `red_quad`。
- 仿真相机光心比实机值沿光轴前移 6cm（link4 网格自遮挡），实机首次接入仍需现场
  确认外参与视野（见 O37）。
- 单帧约 1~2s，目标 stamp 会比仿真当前时间旧约 1s。