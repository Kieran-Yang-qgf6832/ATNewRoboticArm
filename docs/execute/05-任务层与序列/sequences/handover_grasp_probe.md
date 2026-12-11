# handover_grasp_probe

## 用途

六轴交接区近侧抓块的**视觉驱动探针**：

1. `reset` → `ready`；
2. `joint_move` 到 `handover_pregrasp` 做粗定位（块上方附近）；
3. `box_move` 读取 `target_face_big`，走最后一段位置 + 工具轴修正；
4. 回 `idel`。

`box_move` 按臂型 profile 的 `tool_axis` 自动对齐目标面 +Z，六轴配置为
`plus_z`（link6 网格末端即工具端）。因此这条序列同时验证「视觉选帧 + 工具轴对齐」链路。

**当前仍是预期失败序列**：交接区近侧 5D 目标受目标块碰撞阻塞，`box_move`
通常会在控制器预检处被拒绝。它不是成功抓块演示，用于回归该阻塞并检查
目标工具轴方向。

## 命令

```bash
# 终端 1：六轴仿真，加载近/远侧交接区场景
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=false show_rviz:=false record_bag:=false \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 2：相机 TF + usb_stereo 检测（发布 target_face_big / target_face_sky）
ros2 launch view view_sim.launch.py detector:=usb_stereo \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo.xml

# 终端 3：等控制器 active 后运行探针
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tool_axis:=plus_z \
  -p task_sequence:=handover_grasp_probe \
  -p exit_when_idle:=true
```

仿真启动后至少等 20~25 s，确认 `arm_controller`、`sim_pid_controller`、
`joint_state_broadcaster` 都是 `active` 再启动终端 3。启动过早会看到
`service /arm_controller/set_parameters is unavailable`。

> 2026-12-10 21:54 排序规则改为机械臂坐标先上后下后，`target_face_big`
> 选中上层大地块，排序标签 `big_0`（body 名 `big_1`）。下面的预检参考值
> 来自旧相机/旧排序，需以实际日志为准。

手动 `ros2 run` 不读臂型 profile，必须显式给 `tool_axis`；这里要与
`arm_controller/config/arms/6dof.yaml` 的 `plus_z` 一致。用 launch 启动
任务时由 profile 自动注入，不需要该参数。

## 预期现象

- `reset`、`ready` 正常；粗定位 `joint_move` 到 `handover_pregrasp` 可能以
  约 0.20 rad 的 `joint2` 残差结束（控制器锁存指令端点，形成静态偏差）。
  它只影响粗定位，不改变后面 `box_move` 读到的视觉目标；
- `box_move` 先打印目标工具轴日志，例如
  `box_move: tool_axis=plus_z target axis(base_link) [...] axis error 0.000000 deg`。
  这一行说明工具轴已对齐 `target_face_big` 的 +Z（指向箱内）；
- 若检测器未启动，`box_move` 等待 5 s 后报
  `no valid target in frame 'target_face_big'`，任务退出码 1；
- 当前几何下通常继续出现控制器预检拒绝；plus_z 复跑实测（2026-12-10 22:20）：
  `target_face_big` 面心 `[0.327 0.204 0.525]`、面法线 `[-1.000 0.008 0.000]`，
  目标工具轴 `[1.000 -0.008 -0.000]`（+z 指向箱内）；
  `the nearest reachable pose is still 0.256036 m away in position and 69.756 deg away in tool-axis direction`，
  任务退出码 1，臂回到 `idel` 并保持。

旧的固定关节版本会报 `joint3` 跟踪残差和“轨迹被忽略”；改成视觉驱动后
这两种信号不再出现，失败前移到 `box_move` 的目标检查/预检阶段。

## 判据

- 期望（修复碰撞后）：日志出现 `sequence 'handover_grasp_probe' finished`，
  `exit_when_idle:=true` 退出码 0，且抓取位形下 `link1`~`link5` 与目标块
  最小距离 ≥5 mm。
- 当前：退出码 1；失败原因应是 `box_move` 预检拒绝（或检测器缺失导致目标
  超时），而不是朝向算法错误。轴线日志的 `axis error` 应接近 0°。
  baseline 参考值（plus_z，2026-12-10 22:20）：位置差约 0.256 m、工具轴差约 69.8°。
- 离线段 `target_collision` 计数大于 0。

## 离线复核

```bash
python3 src/view/scripts/check_stereo_scenes.py \
  --case 'scene_vision_stereo.json' \
  --report src/view/out/stereo_scenes_report_baseline.json
```

报告里 `big_0`/`big_1`/`sky_0` 的 `stats.target_collision` 会显示所有
5D IK 成功解都因目标块碰撞被拒绝。

## handover_collision_pose（无碰撞测试，当前预检拒绝）

宽限位仿真 + 关闭物块碰撞，用于验证 `box_move` 能否走到侧抓目标位形；
不再观察接触碰撞。序列为 `reset → joint_move ready → box_move → idel`，
仍由 `box_move` 读取 `target_face_big` 驱动。物块 geom 保留视觉与检测用，
只在 `scene_vision_stereo_wide.xml` 里设置 `contype=0 conaffinity=0`；
不再传 `controller_overlay`，`pos_move_precheck_samples` 恢复为 2。

工具轴沿用臂型 profile 的 `plus_z`，与 link6 网格末端的几何一致。
以序列走到 `idel` 且退出码 0 为通过标准。2026-12-11 实跑仍未通过：
`box_move` 在控制器预检处被拒绝（约 0.270 m / 45.8°），任务退出码 1。
面中心目标在现有几何下不可达，本次未改目标或容差，详见
[changelog 2026-12-11/1552](../../../changelog/2026-12-11/1552-六轴交接区无碰撞到位测试.md)。

```bash
# 终端 1：宽限位模型 + 无碰撞物块
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=6dof headless:=false show_rviz:=false record_bag:=false \
  urdf_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/robotic_arm_sim_wide.urdf \
  mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_wide.xml

# 终端 2：相机 TF + usb_stereo
ros2 launch view view_sim.launch.py detector:=usb_stereo display:=true \
  scene_path:=$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_stereo_wide.xml

# 终端 3：等控制器 active 后
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tool_axis:=plus_z \
  -p task_sequence:=handover_collision_pose \
  -p exit_when_idle:=true
```

- 旧的接触碰撞诊断记录（2026-12-10）：位置残差 **0.152 m**、控制器 `joint1`
  跟踪偏差 **0.416 rad**、退出码 1；那是物块接触导致，现在物块不参与碰撞，
  该结果不再适用。
- `robotic_arm_sim_wide.urdf`（joint2/joint4/joint5 放宽）和 wide 场景仅用于仿真；
  实机限位下该侧抓目标不可达。
- 常规验收仍用 `scene_vision_stereo.xml` + 标准 URDF，不要带这个场景。

## 修复方向

当前 4+2 布局的近侧块对六轴臂过近/过大。要让该序列变成真正的抓块演示，
至少需要满足一项：

- 加长工具（测试显示 tool_offset 从 0.039 m 增到 0.20 m 仍差约 65 mm）；
- 缩小近侧块或增大交接区/移动 base；
- 改用眼在手上或可动相机，从不同方位接近；
- 放宽 joint5 限位（会改变实机契约，不默认采纳）。

设计与验收背景见
[ADR 2026-12-10/1418](../../../adr/2026-12-10/1418-六轴近远侧场景与5D抓取验收.md)。

[返回 05 索引](../README.md)。
