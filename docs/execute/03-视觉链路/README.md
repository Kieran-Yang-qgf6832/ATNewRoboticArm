# 03 视觉链路

> 运行指南：只列命令、参数与判据。设计原因见 ADR。
> 视觉已全部收敛到 `view` 包：`r1_block_pick` 已删除，旧的
> `ros2 run/launch r1_block_pick ...` 命令不再可用。

## 入口一览

先构建并加载环境（见 [01 环境依赖与构建](../01-环境依赖与构建.md)）：

```bash
cd <项目根目录> && ./build.sh && source install/setup.bash
ros2 pkg executables view    # 应列出 9 个入口
```

| 目标 | 命令 |
| --- | --- |
| 实机检测 | `ros2 launch view view.launch.py` |
| 仿真检测 | `ros2 launch view view_sim.launch.py` |
| 手眼标定 | `ros2 launch view calib.launch.py` |
| 数值验收 | `ros2 run view check_sim_vision` |

检测器在 `detector:=` 里三选一：`red_quad`（默认）、`r1_block` 或 `usb_stereo`，不会同时启动。

## 实机

```bash
ros2 launch view view.launch.py                        # 默认 red_quad
ros2 launch view view.launch.py detector:=r1_block     # 顶面可见的 RGB-D 场景
ros2 launch view view.launch.py target_kind:=sky_block # 20cm 红蓝双拼天块
ros2 launch view view.launch.py start_camera:=false    # 相机已在别处启动
ros2 launch view view.launch.py camera_tf_source:=handeye calib_file:=/abs/xxx.calib
ros2 launch view view.launch.py detector:=usb_stereo \
  usb_calibration_file:=/abs/stereo_calibration.json
```

`view.launch.py` 一次拉起 RealSense（可用 `start_camera:=false` 关掉）、相机 TF
广播器和一个检测器。无图形环境加 `display:=false`，目标 TF 与消息照常发布。

相机 TF 由 `view/camera_tf_broadcaster` 统一发布，`camera_tf_source` 选数据源：

| 值 | 来源 |
| --- | --- |
| `manual`（默认） | `src/arm_controller/config/arms/<arm_type>.yaml 的 camera 段`，XYZ + RPY（度） |
| `handeye` | easy_handeye2 的 `.calib`（`calib_file`，或按 `handeye_name` 查找） |
| `none` | 外部已有发布器，本 launch 不发相机 TF |

输出统一为 `/target_face`（`robot_msgs/TargetFace`）与同名 TF：

```bash
ros2 topic echo /target_face
ros2 run tf2_ros tf2_echo camera_color_optical_frame target_face
```

`usb_stereo` 例外：按 `detection_mode` 发布不同组合；`handover` 发 `/target_face_big`
与 `/target_face_sky`，`stack` 只发 `/target_face_stack`，旧的 `all/ground/big_top`
仍发对应话题；不再发 `/target_face`。

## 仿真

相机 TF 从 MJCF 解析（含 `<include>`），父帧取相机所在 body：worldbody 为
`base_link`，link4 body 为 `link4`。不启动仿真、不订阅 `/clock`。

```bash
# 终端 1：仿真（先有相机话题）
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision.xml

# 终端 2：相机 TF + 检测
ros2 launch view view_sim.launch.py

# 终端 3：数值验收（退出码 0 = PASS）
ros2 run view check_sim_vision
```

常用场景切换（4dof）：

```bash
# 眼在手上 + r1_block + 天块
ros2 launch view view_sim.launch.py \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_eye_in_hand_skyblock.xml \
  detector:=r1_block

# 单面红箱 / 单面天块（验证单面反推箱体）
ros2 launch view view_sim.launch.py \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_single_face.xml \
  target_face_mode:=top
ros2 launch view view_sim.launch.py \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock_single_face.xml \
  target_kind:=sky_block target_face_mode:=top

# 六轴双目（低 CPU 模式）
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=true show_rviz:=false record_bag:=false \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml
ros2 launch view view_sim.launch.py detector:=usb_stereo \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml
```

仿真节点刻意关闭 `use_sim_time`，改用 `stamp_from_image:=true` 直接取图像时间戳；
图像 QoS 固定 `reliable`，与 CameraPlugin 一致。

## 检测器怎么选

| 检测器 | 可执行文件 | 适用 | 限制 |
| --- | --- | --- | --- |
| `red_quad` | `red_quad_detector` | 默认；HSV 色块 + PnP，35cm 红箱 / 20cm 双拼天块 | 水平侧视场景用它 |
| `r1_block` | `r1_block_detector` | RGB-D 分面，眼在手上、顶面可见的箱子 | 看不到顶面会 `no-target`；单帧约 1~2s |
| `usb_stereo` | `usb_stereo_detector` | 双目 SGBM + 分层聚类，六轴交接区；`handover` 发 `target_face_big`/`target_face_sky`，`stack` 发 `target_face_stack` | 默认 5Hz 最新帧检测；实机需外部双目话题与标定 |
| `calib_board` | `calib_board_detector` | ChArUco 标定板，只由 `calib.launch.py` 启动 | 不作为 `/target_face` 生产者 |

`r1_block` 预览叠加图在 `/r1/blocks/preview`；纯预览用
`detector:=r1_block camera_only:=true`，窗口用 `ros2 run view r1_block_preview`，
两者不要与主检测器重复启动。

## 代码与配置位置

| 内容 | 路径 |
| --- | --- |
| `red_quad` | `src/view/view/red_quad/` |
| `r1_block` | `src/view/view/r1_block/` |
| `usb_stereo` | `src/view/view/usb_stereo/` + 整包复制件 `src/view/usb_view/` |
| `calib_board` | `src/view/view/calib_board/` |
| 相机 TF / 校验工具 | `src/view/view/camera_tf_broadcaster.py`、`src/view/view/check_*.py` |
| launch | `src/view/launch/{view,view_sim,calib}.launch.py` |
| r1 参数 | `src/view/config/r1_block/{block_pick,vision}.yaml` |
| usb_stereo 参数 | `src/view/config/usb_stereo/detector.yaml` |
| 双目仿真场景 | `src/arm_model/model/scene_vision_stereo.xml` |
| 实机相机外参 | `src/arm_controller/config/arms/<arm_type>.yaml 的 camera 段` |

## 通过判据 / 失败信号

- 实机：`/target_face` 有 valid 消息，TF 与图像同 stamp；父帧必须是光学帧。
- 仿真：`check_sim_vision` 退出码 0；面心 ≤20mm、法线 ≤3°、`position_source=POS_BOX_TOP`。
- 单面场景：`mode=single`、`has_box=true`；重投影超
  `single_face_max_reprojection_px` 则 `has_box=false`。
- `tf-missing`：检查相机 TF 链；`target_face_mode:=top` 还需要固定根
  `world_frame:=base_link` 到相机的 TF。
- 设计取舍与目录调整原因见 [ADR](../../adr/2026-12-06/1439-视觉检测统一到view.md)。

## 命令卡

- [view.md](view.md)：实机 RealSense + 检测参数表
- [view_sim.md](view_sim.md)：MuJoCo 相机 + 检测节点与相机 TF
- [r1_block.md](r1_block.md)：r1 RGB-D 分面检测、预览 UI 与眼在手上闭环
- [usb_stereo.md](usb_stereo.md)：双目识别、低 CPU 参数与六轴仿真验收
- [skyblock.md](skyblock.md)：20cm 红蓝双拼天块
- [check_sim_vision.md](check_sim_vision.md)：数值验收
