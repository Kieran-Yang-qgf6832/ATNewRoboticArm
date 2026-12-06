# O39 相机 TF 三处发布、帧名分叉，且 base_frame 在 Python/C++ 之间不一致

- 发现：2026-12-06 09:00
- 状态：已修（单测 + TF 冒烟通过；实机待现场复测）
- 影响：仿真/实机的相机链路无法用同一条命令对比；手动外参与手眼标定可能同时发布
  同一子帧；`check_sim_vision` 与 `task_runner` 对“基座帧”的理解可能分叉
- 相关：[ADR 相机 TF 统一发布](../../adr/2026-12-06/0923-相机TF统一发布.md)、
  [变更记录](../../changelog/2026-12-06/0923-相机TF统一发布.md)、
  [设计约束 C10](../../adr/2026-11-13/1928-设计约束C1-C10.md)

## 现象

1. 仿真相机链是 `link4 → vision_camera_link → vision_camera_optical_frame`，
   实机是 `link4 → camera_link → camera_color_*`；直接比较同名 TF 时数值完全不同。
2. `view.launch.py` 的 `publish_camera_tf` 与 `handeye.launch.py` 都会发布
   `→ camera_link`，两路同时开启时 TF 静默取到其中一条。
3. 工作区 `contracts.yaml` 已改成 `base_frame: link4`，但 C++ 头文件
   `kBaseFrame` 仍是 `"base_link"`；Python 侧（`check_sim_vision`、`view.launch.py`）
   与 C++ 侧（`task_runner`）对基座帧的默认值不一致。

## 根因

- 相机 TF 没有唯一发布方：仿真 launch、实机 launch、手眼 launch 各自拼一条链；
- 帧名没有统一：MuJoCo 相机机体名与 RealSense 帧名混用；
- 相机父帧复用了全局 `base_frame` 契约，而该契约同时被任务层使用，二者语义不同；
- 契约的 Python 读取（运行时 YAML）与 C++ 常量（编译期头文件）没有同步机制。

## 修复

- 新增 `view/camera_tf_broadcaster`，`source:=mjcf|manual|handeye` 三选一，
  仿真和实机共用同一个节点；
- 仿真帧名统一为 `camera_link` / `camera_color_optical_frame`，
  相机插件 `frame_name` 同步修改；
- 实机手动外参改为 `view/config/camera_extrinsics.yaml` 的 XYZ + RPY（度），
  语义与 MJCF 的 `pos` / `xyaxes` 一致；
- `contracts.yaml` 恢复 `base_frame: base_link`，与 `contracts.hpp` 一致；
  相机父帧改由数据源决定（MJCF 父 body 或 YAML `parent_frame`）；
- 删除 `handeye.launch.py`、`view_tf_debug.launch.py`、`robot_contracts/camera_pose.py`。

## 验证

- `pytest src/view/test/test_camera_pose.py`：7 项通过；
- mjcf 源：`tf2_echo link4 camera_color_optical_frame` 得到
  `(-0.120, 0.060, 0.020)`、`q=(0.5, 0.5, -0.5, -0.5)`；
- manual 源：`tf2_echo link4 camera_link` 得到 `(-0.060, 0.060, 0.020)`；
- handeye 源：临时 eye_on_hand `.calib` 正确发布 `link4 → camera_link`；
- `view_sim.launch.py` 与 `view.launch.py`（关相机/检测）均正常启动。

## 注意

- 仿真相机光心仍比实机值沿光轴前移 6 cm（O37），这是有意差异；
- RealSense 彩色光心的 cm 级偏置在 manual 源里按零处理；
- `calib.launch.py` 本轮未改，仍是 `eye_on_base` + `link6`，做标定前需显式覆盖。
