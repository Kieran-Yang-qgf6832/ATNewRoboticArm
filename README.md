# RoboticArm

基于 ROS 2（Jazzy）与 `ros2_control` 的机械臂控制系统，同一构建产物支持 **六轴硬件（默认，joint6
固定、5 个驱动）与四轴**两套模型（launch 参数 `arm_type:=6dof|4dof`），以及 **MuJoCo 仿真**与
**实机（USB CDC → MCU）**两种运行模式。内置 Pinocchio 运动学/动力学计算、控制器侧状态机、
配置驱动的任务层，以及基于 FIGAROH + CMA-ES 的动力学参数辨识工作流。

> **当前状态**
> - 仿真链路端到端验证通过（含 MuJoCo 深度相机与红色目标检测）；
> - 实机链路 loopback 冒烟通过，**尚未真机上电验证**；上电前必须先做 5 轴仿真验收；
> - F1–F12、O1–O16 已闭环（O1 已证伪），R1–R4、R6 已处理；**R5 固件无指令看门狗仍未实现**（拔线≠停机）。

## 特性

- **双运行模式**：同一上层控制器 `ArmController`
  - 仿真：`ArmController → SimPidController → mujoco_ros2_control`
  - 实机：`ArmController → ArmRealInterfaces → USB CDC → MCU`
- **控制器侧 FSM**：`idel` / `reset` / `cart_traj` / `joint_traj` / `servo` /
  `admittance` / `teach_pendant` / `measure` / `inertial_hold`，通过 `exp_state` 切换。
- **基座运动补偿**：`inertial_hold` 状态让末端在 world 系保持固定位姿，同时基座按
  x/y 平移 + yaw 运动；基座位姿/速度/加速度由仿真插件以 500 Hz 发布
  （`robot_msgs/BaseMotionState`），控制器按时间戳外推后做运动学补偿。
  仿真基线：位置 RMS 0.42 mm、姿态峰值 0.36°。见
  [docs/execute/10-基座运动补偿.md](docs/execute/10-基座运动补偿.md)。
- **臂型 profile**：`src/launch_pack/config/arms/<arm_type>.yaml` 统一描述模型目录、关节列表、
  末端 frame、任务映射（六轴 `tool_axis_5d` / 四轴 `xz_axis2d`）、增益与任务配置；launch 按
  `arm_type` 自动展开，切换臂型不需要改代码或 launch 文件。四轴细节见
  [02 仿真运行 § 四轴臂型](docs/execute/02-仿真运行/task_sim.md)。
- **配置驱动任务层**：任务写在 `src/tasks/config/tasks.yaml`（四轴为 `tasks_4dof.yaml`），
  新增任务不需要改 C++；步骤类型是封闭集合，集中在 `src/tasks/executor/step_types.cpp`。
- **模型无关的计算分层**：`ArmSolve → IKSolver → ModelBase + TaskMapping`。
- **轨迹**：五次 Hermite/Bezier 段插值；多路点用 C³ 七次 Bezier，支持 1..8 个用户路点。
- **参数辨识**：激励轨迹 + 真实 `qacc` 测量 + FIGAROH 辨识 + 物理投影，参数误差约 0.39%。
- **视觉链路**：HSV → 四边形 → 深度分面 → PnP / 箱体顶面反算，发布 `TargetFace` 与目标面 TF
  （`target_face_mode=top` 时无论相机装在哪都发布箱体顶面）；同时支持 35cm 红色立方体与
  20cm 红蓝双拼天块（`dual_color:=true`，见 `docs/execute/03-视觉链路/README.md`）。
- **实时安全**：500 Hz 热路径不做 ROS 参数读写、不做动态内存分配；不可达目标在下发前拒绝。
- **实机兼容**：5 自由度（joint6 固定）、关节标定、5 轴仿真与断链检查清单。

## 架构

```
ArmController (500 Hz, controller_interface)
  ├── 仿真: ArmController → SimPidController → mujoco_ros2_control/MujocoSystem
  └── 实机: ArmController → ArmRealInterfaces → USB CDC (libusb) → MCU

ArmSolve → IKSolver → ModelBase (Pinocchio) + TaskMapping
tasks/task_runner（普通 ROS 线程）→ exp_state / 轨迹话题 → ArmController
```

控制配置：`src/launch_pack/config/ros2_controller.yaml`（仿真 500 Hz）；
实机差异用 `ros2_controller_real.yaml` 叠加覆盖（100 Hz、`task_dim=5`、`real_mode=true`、
`allow_constrained_traj=false`、重力前馈关闭）。

## 快速开始

### 构建

```bash
cd <项目根目录>
./build.sh                 # 带 --symlink-install，并钉住系统 Python
source install/setup.bash
```

`./build.sh` 等于 `colcon build --symlink-install --cmake-args -DPython3_EXECUTABLE=/usr/bin/python3`：
本机 `~/.bashrc` 把 `~/.pixi/bin` 前置到 `PATH`，不钉住解释器时 CMake 会选中 pixi 的
`python3`（缺 `catkin_pkg` / `empy`），configure 阶段整包失败。多出的参数原样透传给
colcon，例如 `./build.sh --packages-select arm_controller`。详见
[01 环境依赖与构建](docs/execute/01-环境依赖与构建.md)。

### 仿真

```bash
# 仿真 + 任务（推荐入口，默认 Qt joint_console）
ros2 launch launch_pack arm_task_sim.launch.py

# 任意序列
ros2 launch launch_pack arm_task_sim.launch.py task_sequence:=pos_move_demo

# 四轴（不写 arm_type 时默认 6dof，即六轴硬件的 5 自由度模型）：模型、关节列表、任务配置全部由 profile 自动切换
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof
ros2 launch launch_pack arm_task_sim.launch.py arm_type:=4dof task_sequence:=reset_then_joint

# 带视觉的抬高场景 + box_move（默认 35cm 红箱）
ros2 launch launch_pack arm_task_vision_sim.launch.py

# 20cm 红蓝双拼天块（场景 + 检测 + 专用抓取序列）
ros2 launch launch_pack arm_task_vision_sim.launch.py \
    mujoco_model:=$(ros2 pkg prefix arm_model)/share/arm_model/model_4dof/scene_vision_skyblock.xml \
    target_kind:=sky_block task_sequence:=box_move_demo_sky

# 六轴交接区 wide 限位无碰撞到位测试（joint5 ±0.8，物块不参与碰撞）
ros2 launch launch_pack handover_collision_sim.launch.py

# 自动 box_pregrasp 验收（仿真专用 joint5 ±1.2；实机 10cm 限制见 docs/bugs O45）
ros2 launch launch_pack handover_pregrasp_sim.launch.py

# 基座运动补偿 / 末端惯性空间保持（mocap 基座 + 动态 TF）
ros2 launch arm_base_motion inertial_hold_sim.launch.py
ros2 run arm_base_motion evaluate_inertial_hold.py --duration 30
```

### 实机

> **先读 [实机首次运行与标定](docs/execute/04-实机首次运行与标定/README.md)**：USB 权限、loopback、
> 关节标定、Phase 3.5 5 轴仿真验收、Phase 6.5 断链验证。未标定前只允许 `idel`。

```bash
# 无硬件冒烟
ros2 launch launch_pack arm_real.launch.py loopback:=true

# 接真机
ros2 launch launch_pack arm_real.launch.py

# 四轴实机（motor_count=4，标定表自动切到 joint_calibration_4dof.yaml）
ros2 launch launch_pack arm_real.launch.py arm_type:=4dof loopback:=true
ros2 launch launch_pack arm_real.launch.py arm_type:=4dof
```

> 仿真与实机启动控制器时都自动录 rosbag（`/joint_states` + `/arm_controller/joint_command`），
> 默认落在项目根的 `.ros/ros2bags/`；`record_bag:=false` 关闭。话题清单与回放见
> [02 仿真运行](docs/execute/02-仿真运行/rosbag.md)。

### 参数辨识

```bash
ros2 launch launch_pack arm_measure_sim.launch.py
ros2 run parameter_identify identify_arm \
  --csv measured_for_identification.csv \
  --urdf src/arm_model/model/robotic_arm.urdf \
  --output /tmp/robotic_arm_identified.urdf \
  --config src/parameter_identify/config/identify.yaml \
  --report /tmp/robotic_arm_identify_report.yaml

# 四轴：测量与离线辨识都要换成 model_4dof / identify_4dof.yaml
ros2 launch launch_pack arm_measure_sim.launch.py arm_type:=4dof
ros2 run parameter_identify identify_arm \
  --csv measured_for_identification.csv \
  --urdf src/arm_model/model_4dof/robotic_arm.urdf \
  --output /tmp/robotic_arm_4dof_identified.urdf \
  --config src/parameter_identify/config/identify_4dof.yaml \
  --report /tmp/robotic_arm_4dof_identify_report.yaml
```

## 文档地图

| 入口 | 内容 |
| --- | --- |
| [docs/README.md](docs/README.md) | 职责矩阵、单一事实源与维护规则 |
| [docs/execute/](docs/execute/README.md) | 环境、构建、仿真/实机运行、标定、任务层、参数辨识、排错 |
| [docs/adr/](docs/adr/README.md) | 技术选型、设计原因、备选方案与决策 |
| [docs/bugs/](docs/bugs/README.md) | 缺陷的完整生命周期（发现、分析、修复、验证） |
| [docs/changelog/](docs/changelog/README.md) | 有意义的版本/功能/兼容性变化 |
| [CLAUDE.md](CLAUDE.md) | AI 助手的工作规则与导航 |

> `docs/teach/` 是本地教学材料，被 `.git/info/exclude` 排除，不随仓库分发。

## 软件包

| 包 | 类型 | 说明 |
| --- | --- | --- |
| `arm_controller` | ament_cmake | 控制核心，导出 `ArmController` / `SimPidController` / `ArmRealInterfaces` 三个插件 |
| `tasks` | ament_cmake | 配置驱动任务层与 `task_runner` |
| `arm_model` | ament_cmake | 六轴 `model/`（5 轴）与四轴 `model_4dof/` 的 URDF、STL、MJCF 场景 |
| `launch_pack` | ament_cmake | launch、臂型 profile（`config/arms/<arm_type>.yaml`）、控制器 YAML、RViz 配置 |
| `mujoco_ros2_control` | ament_cmake | MuJoCo 的 ros2_control 插件（第三方） |
| `parameter_identify` | ament_python | 离线参数辨识 CLI（`identify_arm`） |
| `view` | ament_python | 红色目标检测、仿真相机 TF、数值验收 |
| `robot_msgs` | ament_cmake | `CartTrajCmd` / `JointTrajCmd` / `AdmittanceCmd` / `ServoCtrlCmd` / `WaypointTrajCmd` / `BaseMotionState` / `InertialHoldStatus` 等 |
| `arm_base_motion` | ament_cmake | 基座运动补偿仿真支撑：mocap 基座驱动插件、`world→base_link` TF 节点、MJCF 生成与误差统计脚本、一键 launch |

## 第三方库

- [`libcmaes`](https://github.com/CMA-ES/libcmaes)：CMA-ES 优化库。
- [`figaroh-plus`](https://github.com/thanhndv212/figaroh-plus)：FIGAROH 动力学参数辨识。
- [`mujoco_ros2_control`](https://github.com/ros-controls/mujoco_ros2_control)：MuJoCo 的 ros2_control 插件。

## 开发约定

实时约束、参数声明、接口同步与文档维护约定见
[开发约定](docs/execute/08-开发约定.md) 与 [设计约束 C1–C10](docs/adr/2026-11-13/1928-设计约束C1-C10.md)。
