# 四轴 URDF 打开 floating_base 后 ros2_control 统计线程崩溃

- 时间：2026-12-01 00:30
- 组件：`arm_model/model_4dof/robotic_arm.urdf` · `mujoco_ros2_control` v0.1.2 · `ros2_control`（pal_statistics）
- 触发场景：`arm_type:=4dof` 且 `floating_base:=true`（任何 MJCF 场景）

## 现象

`ros2_control_node` 在 `Resource Manager has been successfully initialized. Starting Controller Manager services...`
之后、控制器加载期间直接 abort：

```
terminate called after throwing an instance of 'std::bad_variant_access'
  what():  std::get: wrong index for variant
#12 controller_manager::ControllerManager::update(...)
#11 pal_statistics::StatisticsRegistry::publishAsync()
#10 pal_statistics::RegistrationList::doUpdate()
#9  libhardware_interface.so ...
```

偶发（换成固定基座后也会出现一次）的另一种形态：

```
terminate called after throwing an instance of 'std::runtime_error'
  what():  Data type : 'unknown' cannot be casted to double.
```

两者都发生在 hardware 统计注册/刷新线程里，说明某个 state interface 在
`Registering statistics for: arm_hw` 时还没初始化成 `double`。

## 取证

| 组合 | 结果 |
| --- | --- |
| 4dof + floating + `model_4dof/scene.xml`（固定基座 MJCF） | 崩 |
| 4dof + floating + 生成的 mocap MJCF | 崩 |
| 4dof + fixed + `scene.xml` | 正常 |
| 4dof + fixed + 生成的 mocap MJCF | 正常 |
| 6dof + floating + `scene.xml` | 正常 |
| 6dof + floating + mocap MJCF | 正常 |

`<ros2_control>` 块在 floating / 固定两种展开下逐字节相同；展开后的 link/joint
清单没有重复项；四轴与六轴的 URDF 接口集合完全同构（position/velocity/effort/
acceleration × 关节数）。差异只有「关节数 4 vs 6」与「URDF 是否去掉 world 固定关节」。

## 根因（当前结论）

尚未闭环。现有证据指向 `mujoco_ros2_control` 在 4 关节 + 浮动基座组合下，
某个 state interface 的 `DataType` 未被初始化（`unknown`）就被
`controller_manager` 的统计线程读取；`pal_statistics` 用 `std::get<double>` 取值，
于是抛 `bad_variant_access` / `runtime_error`。六轴的 6 关节路径不触发。

## 临时处置

`arm_base_motion/launch/inertial_hold_sim.launch.py` 在 `arm_type:=4dof` 时传
`floating_base:=false`，并跳过 `base_motion_tf_node`：

- 控制器只从 `base_motion_state` 取基座位姿，数值验收（`position_error` /
  `q4_error` / `ik_converged`）不受影响；
- 代价：RViz 里基座静止（`robot_state_publisher` 发布静态 `world→base_link`），
  与 MuJoCo 的实际基座运动不一致。

## 待办

1. 在 `mujoco_system_interface` 的 `register_joints` 阶段把每个
   `acceleration_interface.state_` 等显式初始化为 0，并确认 `StateInterface`
   的 data type 在 `on_activate` 前已确定；
2. 若初始化顺序是根因，评估在 `controller_manager` 侧延迟统计注册（升级
   `ros2_control` 或加 `enable_statistics=false` 开关）；
3. 修复后用 `4dof + floating + mocap` 连续启动 5 次确认不再崩，再恢复四轴的
   动态 TF 与 RViz 演示。
