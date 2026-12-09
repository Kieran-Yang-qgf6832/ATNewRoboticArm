# usb_stereo

## 用途

`view/view/usb_stereo/` 下的双目检测器，由 `view/usb_view/` 整包复制件提供识别算法。
订阅左右两路 RGB 图像，发布 `robot_msgs/TargetFace` 与同名 TF；天空块发顶面，
大地块发最正对相机的可见面，两者 `pose.orientation` 的 +Z 都指向块内。

## 六轴仿真（低 CPU 模式）

```bash
# 终端 1：仿真（只启动一个检测程序）
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=true show_rviz:=false record_bag:=false \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 2：相机 TF + 双目检测
ros2 launch view view_sim.launch.py detector:=usb_stereo \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 3：大地块可见面验收
ros2 run view check_sim_vision --ros-args \
  -p target_kind:=face -p box_center:=[0.15,0.28,0.175] \
  -p box_size:=0.35 -p box_yaw_deg:=180.0 \
  -p allow_single_mode:=true -p samples:=10
```

天空块顶面验收把终端 2 加 `target_kind:=sky_block`，终端 3 改为：

```bash
ros2 run view check_sim_vision --ros-args \
  -p target_kind:=top_face -p box_center:=[0.15,-0.30,0.10] \
  -p box_size:=0.2 -p samples:=10
```

进程管理：同一时刻只允许一个检测器；结束按顺序 Ctrl-C 终端 2、终端 1，确认
`ps -eo pid,args | grep usb_stereo_detector` 无残留。低 CPU 默认 2 Hz / 48 视差 /
7 窗口 / 单线程 BLAS+OMP，实测检测进程 CPU 峰值 41.9%（上限 60%）。

## 10 场景矩阵与批量验收

场景文件：`src/arm_model/model/scene_vision_stereo*.xml`，真值：
`src/arm_model/model/stereo_truth/*.json`。交接区中心 `(0.75,0,0)`，机械臂 base 在原点，
双目相机固定在 `(0,0,0.20)` 水平朝 +x 看交接区。

```bash
# 重新生成场景（改数量/位姿后必须重跑）
python3 src/view/scripts/generate_stereo_scenes.py --out-dir src/arm_model/model

# 离线批量验收：识别 + 全目标面 IK + 碰撞
python3 src/view/scripts/check_stereo_scenes.py \
  --report src/view/out/stereo_scenes_report.json
```

10 个 case：baseline 4+2、offset10、yaw15、yaw_offset、stack_offset、few 2+1、
mid 6+3、many 10+5、sky_edge、three_layers。当前结果（第 3 轮）：

| case | 结果 |
| --- | --- |
| baseline / offset10 / yaw15 / yaw_offset / stack_offset / few | PASS |
| mid 6+3 | FAIL：召回 67% |
| many 10+5 | FAIL：召回 27%，IK/碰撞 12/15 |
| sky_edge | FAIL：召回 71% |
| three_layers | FAIL：召回 50%，位置 56.2mm |

失败主因是固定侧视相机在密集堆叠下的互相遮挡；many 还有高层大块抓取点不可达。
IK 判据为 position-only 残差 ≤5mm，面朝向由 `face_pose` 保证，不证明 5D 姿态收敛。
另：ROS 相机插件图像中机械臂实体进入画面，离线 Renderer 默认不显示该 geom 组，
因此 ROS 链路 `check_sim_vision` 尚未通过，作为残留问题。
详见 `docs/adr/2026-12-09/1121-六轴双目场景矩阵与可达性验证.md`。

## 实机

两路相机话题与光学帧 TF 由外部相机驱动提供，`view` 不采集 USB 相机：

```bash
ros2 launch view view.launch.py detector:=usb_stereo \
  left_color_topic:=/cam_left/color right_color_topic:=/cam_right/color \
  left_info_topic:=/cam_left/camera_info right_info_topic:=/cam_right/camera_info \
  left_optical_frame:=cam_left_optical_frame \
  right_optical_frame:=cam_right_optical_frame \
  usb_calibration_file:=/abs/stereo_calibration.json
```

`usb_calibration_file` 留空时按 CameraInfo+TF 推导无畸变双目配置；有标定文件时
按 OpenCV `stereoRectify` JSON 做去畸变/校正。

## 参数

| 参数 | 默认 | 说明 |
| --- | --- | --- |
| `detector` | `red_quad` | 三选一：`red_quad` / `r1_block` / `usb_stereo` |
| `detection_rate_hz` | 2.0 | 检测节流，0 表示不节流；提高会增加 CPU |
| `sgbm_num_disparities` | 48 | 必须 16 的倍数；本场景最低 48，32 会截断近面 |
| `sgbm_block_size` | 7 | SGBM 匹配窗口，奇数 |
| `stamp_from_image` | false | 仿真必须 true，直接信任图像时间戳 |
| `target_kind` | big | 选 big / sky 类目标发布到 `TargetFace` |
| `calibration_file` | 空 | 实机双目标定 JSON；仿真留空 |
| `detection_topic` | `/usb_stereo/detections` | JSON 诊断，含类别与整批结果 |

## 通过判据

- 原版：`usb_view` pytest 38 项通过；`view/usb_stereo/test` 7 项通过。
- ROS：大块面心 ≤20mm、法线 ≤3°、箱心 ≤15mm；天空块顶面心 ≤20mm、法线 ≤3°。
- 低 CPU：检测进程 CPU 占用 <60%；同一时刻仅一个检测程序。

## 失败信号

| 现象 | 原因 |
| --- | --- |
| `no-pair` | 左右目图像时间差超过 `max_frame_skew_ms` |
| `no-intrinsics` / `intrinsics-size` | 两路 CameraInfo 缺失或分辨率与图像不符 |
| `tf-missing` | `base_link → 左/右光学帧` TF 链不通 |
| `no-target` | HSV/视差/聚类/尺寸约束未选出目标，见 `/usb_stereo/detections` 的 issues |
| `calibration-error` | 实机标定文件缺失或形状非法 |

## 与复制件的关系

算法细节、场景生成、批量评估与 golden baseline 见
`src/view/usb_view/README.md`。原版脚本需要含 mujoco 的解释器，运行方式：

```bash
cd src/view/usb_view
PYTEST_DISABLE_PLUGIN_AUTOLOAD=1 python3 -m pytest tests/
python3 scripts/evaluate_vision.py
```
