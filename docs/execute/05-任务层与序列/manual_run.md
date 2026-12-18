# manual_run

## 用途

不起一条龙 launch，而是先启动控制/视觉链路，再用 `ros2 run tasks task_runner` 单独启动任务层。
适合反复换序列调试；实机链路（`arm_real.launch.py`）本身不启动任务层，也必须用这种方式起任务。

## 前置条件

- `task_runner` 不会拉起控制器、TF 或视觉节点，必须先启动对应链路。
- 四轴必须显式传 `tasks_config`、`joints`、`ee_frame`：默认值按 5 轴六轴硬件走，只给四轴链路时
  `joint5` 缺失，会一直报 `no usable /joint_states`（见
  [2237-四轴任务层默认六轴关节列表](../../bugs/2026-11-30/2237-四轴任务层默认六轴关节列表.md)）。
- `task_sequence` 是**序列名**，不是步骤列表。
- 以下命令默认已 `source install/setup.bash`，`$(ros2 pkg prefix ...)` 才能展开。

## 完整命令

模板统一用 `reset_then_joint` 做冒烟序列；换成下方清单里的任意序列名即可。

### 仿真 · 六轴

```bash
# 终端 1：仿真控制链路（六轴默认）
ros2 launch launch_pack arm_controller_test_sim.launch.py

# 终端 2：任务层
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tool_axis:="minus_z" \
  -p task_sequence:="reset_then_joint"
```

六轴的 `tasks_config`（`tasks.yaml`）、`joints`（joint1..joint5）、`ee_frame`（link6）都是默认值，
不用再传；`tool_axis` 来自臂型配置 `arm_controller/config/arms/6dof.yaml`。

### 仿真 · 四轴

```bash
# 终端 1：仿真控制链路
ros2 launch launch_pack arm_controller_test_sim.launch.py arm_type:=4dof

# 终端 2：任务层
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tasks_config:="$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml" \
  -p joints:="[joint1,joint2,joint3,joint4]" \
  -p ee_frame:=link4 \
  -p tool_axis:="minus_x" \
  -p box_move_tool_axis:=false \
  -p task_sequence:="reset_then_joint"
```

`tool_axis: minus_x` 与 `box_move_tool_axis: false` 来自臂型配置
`arm_controller/config/arms/4dof.yaml`；单独启动任务层时必须显式传这两个参数。

### 实机 · 六轴

```bash
# 终端 1：实机控制链路
ros2 launch launch_pack arm_real.launch.py

# 终端 2：任务层（实机不加 use_sim_time）
ros2 run tasks task_runner --ros-args \
  -p tool_axis:="minus_z" \
  -p task_sequence:="reset_then_joint"
```

### 实机 · 四轴

```bash
# 终端 1：实机控制链路
ros2 launch launch_pack arm_real.launch.py arm_type:=4dof

# 终端 2：任务层
ros2 run tasks task_runner --ros-args \
  -p tasks_config:="$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml" \
  -p joints:="[joint1,joint2,joint3,joint4]" \
  -p ee_frame:=link4 \
  -p tool_axis:="minus_x" \
  -p box_move_tool_axis:=false \
  -p task_sequence:="reset_then_joint"
```

## 视觉序列的额外前置

`box_move_demo` 等序列要读 `/target_face`，必须在任务层之前把相机 TF 与检测节点起好。
用 `usb_stereo` 时目标在两路 `/target_face_big`、`/target_face_sky` 上；在 `box_move`
步骤里显式写 `frame: target_face_big` 或 `frame: target_face_sky` 即可选择类别。

### 仿真 · 六轴

```bash
# 终端 1：抬高视觉场景（box_pregrasp 按该场景标定）
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  mujoco_model:="$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_raised.xml"

# 终端 2：相机 TF + 检测
ros2 launch view view_sim.launch.py \
  scene_path:="$(ros2 pkg prefix arm_model)/share/arm_model/model/scene_vision_raised.xml" \
  target_face_mode:=frontal

# 终端 3：任务层
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tool_axis:="minus_z" \
  -p task_sequence:="box_move_demo"
```

> 六轴 `box_move_demo` 当前受
> [O18](../../bugs/2026-11-14/1730-模型更新后目标点未重测.md) 影响：目标点未按新模型重测，
> 预检会拒绝，臂不会运动。等 O18 修复后再用这条链路。
>
> 交接区近/远侧场景的抓块探针 `handover_grasp_probe` 已改为视觉驱动：
> 粗定位后由 `box_move` 读取 `target_face_big`，按臂型 `tool_axis` 自动对齐
> 目标面 +Z；当前因机械臂 `link3`~`link5` 与目标块穿插而在 `box_move`
> 预检处**预期失败**。运行方法与失败信号见
> [handover_grasp_probe](sequences/handover_grasp_probe.md)，5D 验收结果见
> [usb_stereo](../03-视觉链路/usb_stereo.md)。
>
> wide 限位 + 无碰撞的到位验收不需要手动三终端，直接用
> `ros2 launch launch_pack handover_collision_sim.launch.py`；运行、验收与
> joint5 限位排查见
> [handover_collision_pose](sequences/handover_collision_pose.md)。
>
> 自动 pregrasp 验收（`handover_box_pregrasp`）使用通用视觉 launch 组合参数，
> 固定仿真专用 joint5 ±1.2 模型，序列结束自动退出；实机 10 cm 可行性限制见
> [O45](../../bugs/2026-12-12/2010-box_pregrasp十厘米外侧点超出实机joint5限位.md)。
> 完整命令与验收日志见
> [handover_box_pregrasp](sequences/handover_box_pregrasp.md)。

### 仿真 · 四轴

```bash
# 终端 1：视觉场景 + suction 插件
ros2 launch launch_pack arm_controller_test_sim.launch.py \
  arm_type:=4dof \
  mujoco_model:="$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision.xml" \
  controller_overlay:="$(ros2 pkg prefix launch_pack)/share/launch_pack/config/ros2_controller_vision_4dof.yaml"

# 终端 2：相机 TF + 检测（侧视相机看不到顶面，必须 top）
ros2 launch view view_sim.launch.py \
  scene_path:="$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision.xml" \
  target_face_mode:=top

# 终端 3：任务层
ros2 run tasks task_runner --ros-args \
  -p use_sim_time:=true \
  -p tasks_config:="$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml" \
  -p joints:="[joint1,joint2,joint3,joint4]" \
  -p ee_frame:=link4 \
  -p tool_axis:="minus_x" \
  -p box_move_tool_axis:=false \
  -p task_sequence:="box_move_demo"
```

`controller_overlay` 用来在 `scene_vision.xml` 下加载 `SuctionPlugin`；普通 `scene.xml`
没有 `suction_weld`，不能用这个覆盖文件。

### 实机 · 四轴

```bash
# 终端 1：实机控制链路
ros2 launch launch_pack arm_real.launch.py arm_type:=4dof

# 终端 2：相机 + 检测；外参取 arm_controller/config/arms/4dof.yaml 的 camera 段，发布 link4 -> camera_link
ros2 launch view view.launch.py arm_type:=4dof target_face_mode:=top

# 终端 3：任务层
ros2 run tasks task_runner --ros-args \
  -p tasks_config:="$(ros2 pkg prefix tasks)/share/tasks/config/tasks_4dof.yaml" \
  -p joints:="[joint1,joint2,joint3,joint4]" \
  -p ee_frame:=link4 \
  -p tool_axis:="minus_x" \
  -p box_move_tool_axis:=false \
  -p task_sequence:="box_move_demo"
```

实机四轴没有气泵：`tool` 步骤只发 `/tool_cmd`，箱子不会被吸起，`box_move_demo`
只验证视觉对位与轨迹。

### 实机 · 六轴

```bash
# 终端 1：实机控制链路
ros2 launch launch_pack arm_real.launch.py

# 终端 2：相机 + 检测 + 手眼外参（先按 09 完成标定）
ros2 launch view view.launch.py camera_tf_source:=handeye

# 终端 3：任务层
ros2 run tasks task_runner --ros-args \
  -p tool_axis:="minus_z" \
  -p task_sequence:="box_move_demo"
```

> 同样是 O18 受影响序列；另外外参必须来自手眼标定，见
> [09 手眼标定](../09-手眼标定.md)。

## 常用序列清单

四轴入口是 `config/tasks_4dof.yaml`（任务文件在 `tasks/4dof/`），六轴入口是
`config/tasks.yaml`（任务文件在 `tasks/6dof/`）；两套序列不完全相同。

### 正例

| 序列 | 用途 | 六轴 | 四轴 | 备注 |
| --- | --- | --- | --- | --- |
| `reset_only` | 最小冒烟：复位后回 idle | ✓ | ✓ | |
| `reset_then_joint` | 复位后关节运动到 ready | ✓ | ✓ | 推荐首次验证 |
| `ready_then_cart` | 先到 ready 再做相对笛卡尔运动 | ✓ | ✓ | |
| `pick_demo` | 接近、吸附、下降的相对取放 | ✓ | ✓ | 实机四轴无气泵，只验证动作 |
| `cart_cycle_large` | 大幅笛卡尔循环 | — | ✓ | |
| `pos_move_demo` | 纯位置下降到 ready 下方 5 cm | ✓* | ✓ | 六轴受 O18 |
| `pos_move_direct` | 直接给基座系坐标的 `pos_move` | ✓* | ✓ | 六轴坐标按旧模型 |
| `pos_axis_demo` | 带工具轴 `orientation` 的 `pos_move` | ✓* | ✓ | 六轴受 O18 |
| `box_move_demo` | 视觉抓块闭环（35 cm 红箱） | ✓* | ✓ | 需视觉前置；六轴受 O18 |
| `box_move_demo_sky` | 20 cm 红蓝天块抓取 | — | ✓ | 需 `sky_block` 与天块场景 |
| `box_move_eih_sky` | 眼在手上天块抓取 | — | ✓ | 需眼在手上场景，见 [03](../03-视觉链路/README.md) |
| `handover_box_pregrasp` | 自动 10 cm pregrasp + box_move | ✓ | — | 通用视觉 launch 组合，仿真专用 joint5 ±1.2；见 [handover_box_pregrasp](sequences/handover_box_pregrasp.md) |
| `pick_back_place_front` | 堆塔循环（stack TF + 按层抓放，满塔结束） | ✓ | — | 仿真场景专用；见 [pick_back_place_front](sequences/pick_back_place_front.md) |
| `joint_console_only` | 终端逐项输入关节角（rad） | ✓ | ✓ | 必须 `ros2 run` 才有 stdin |
| `joint_console_ui` | Qt 关节控制窗口（rad） | ✓ | ✓ | 需图形会话 |
| `admittance_demo` | 自由导纳 / 导纳轨迹 | — | ✓ | 需外力 |
| `teach_demo` | 零力拖动示教 | — | ✓ | 需外力 |
| `waypoints_joint_*` / `waypoints_cart_*` | 多路点关节/笛卡尔回归 | ✓ | ✓ | 子集不同，见 [waypoints](sequences/waypoints.md) |

`*` 表示六轴目标点仍受
[O18](../../bugs/2026-11-14/1730-模型更新后目标点未重测.md) 影响：`pos_move_demo` / `pos_move_direct`
会跑到按旧模型给的坐标（`pos_move_demo` 实测偏约 0.38 m 且退出码仍为 0），
`pos_axis_demo` / `box_move_demo` 会在下发前被预检拒绝。

### 反例（预期失败）

| 序列 | 用途 | 六轴 | 四轴 | 备注 |
| --- | --- | --- | --- | --- |
| `reset_then_cart` | 零位形直接笛卡尔运动 | ✓ | ✓ | 工作空间边界，预检拒绝 |
| `unreachable_near` | 近处不可达目标 | ✓ | ✓ | |
| `unreachable_far` | 远超工作空间 | ✓ | ✓ | |
| `pos_move_near` | ready 上方 +5 cm（六轴）/ +25 cm（四轴） | ✓ | ✓ | |
| `box_move_low` | 低处视觉场景抓取 | ✓ | — | 受 O18 |
| `handover_grasp_probe` | 交接区近侧视觉抓块探针（box_move） | ✓ | — | 目标块碰撞，box_move 预检拒绝；见 [handover_grasp_probe](sequences/handover_grasp_probe.md) |

这些序列退出码 1 是正确行为，不要当成故障。

## 常驻与换序列

`ros2 run tasks task_runner` 默认常驻（`exit_when_idle:=false`）：序列跑完节点不退，可以继续下发下一条：

```bash
ros2 param set /task_runner task_sequence "ready_then_cart"
```

想让进程跑完即退，在启动命令里加 `-p exit_when_idle:=true`。

## 通过判据

- 日志出现 `sequence '<name>' finished`（`/task_status` 同步收到 `sequence:finished <name>`）；
- 加了 `exit_when_idle:=true` 时进程退出码 0。

## 失败信号

- 四轴漏传 `joints` / `ee_frame` / `tasks_config`：报 `no usable /joint_states`，并提示缺少
  `joint5`，见 [2237](../../bugs/2026-11-30/2237-四轴任务层默认六轴关节列表.md)。
- 仿真漏 `use_sim_time:=true`：TF 与任务时间基准不一致，查找目标或等待状态超时。
- `box_move` 报目标无效或时间戳过期：先确认视觉前置已起、`target_face_mode` 与臂型匹配，
  见 [03 视觉链路](../03-视觉链路/README.md)。
- 六轴位置类序列「通过」但位置明显不对：核对是否命中 O18，不要按任务层故障排查。
