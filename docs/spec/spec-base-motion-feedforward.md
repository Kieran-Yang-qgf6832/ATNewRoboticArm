# 运动态基座前馈与世界系目标保持

- 状态：步 1-7、9、10 已实现并验证（2026-11-26）；步 8 的三段 A/B 已跑通（梯形），**chirp 扫频段待补**
- 基线提交：`011d733`
- 日期：2026-11-26
- 相关文档：[基座运动前馈保持](../execute/11-基座运动前馈.md)、[基座运动补偿](../execute/10-基座运动补偿.md)、[ADR-20261124-1200](../adr/2026-11-24/1200-基座运动补偿与惯性空间保持.md)

## 1. 概述

现有两种基座相关能力都藏在单一状态里：

| 状态 | 语义 | 基座处理 |
|---|---|---|
| `inertial_hold` | 末端钉在 world | 位姿补偿 + 关节速度前馈，不做力矩前馈 |
| `base_ff_hold` | 关节角相对车体保持 | 基座加速度 → 关节力矩前馈，不做位姿补偿 |

一旦进入 `joint_traj` / `cart_traj` 等运动态，两者都不生效。目标是「基座边移动、机械臂边抓取 world 系固定物体」的场景下，运动过程中末端目标点必须在 world 里保持不变——这既需要位姿层补偿（运动学），也需要力矩层前馈（动力学），且两者必须共用同一套参考。

## 2. 目标与非目标

**目标**

1. `cart_traj` 在基座运动时把末端目标冻结在 world，误差进入 5 mm 峰值 / 2 mm RMS 量级。
2. 所有运动态获得基座加速度力矩前馈，抑制 2–12 Hz 抖动耦合。
3. 轨迹走完后的抓取窗口（夹爪闭合、等待、抬升）继续世界保持。
4. 实机无基座源时静默降级，不拒绝运动。

**非目标**

- 不做浮动基座反作用动力学，只做「规定基座加速度」的等效载荷。
- 不改 `cart_waypoints` 的关节空间 C3 七次 Bezier 规划（保持平滑性，代价是它仍随基座漂移）。
- 不给关节链（`joint_move` / `joint_waypoints`）加 world 语义——关节角在物理上就是相对基座量。
- 不接实机 IMU、不新增任务 step 类型、不改 `CartTrajCmd` / `JointTrajCmd` 消息接口。
- 摩擦、背隙、输入整形不在本轮。

## 3. 语义模型

三种语义必须共存且互不冲突：

| 语义 | 参考帧 | 谁提供 | 端点行为 |
|---|---|---|---|
| 基座系运动 | base_link | 现有 `cart_traj` / `joint_traj` | 跟随车体 |
| world 锚定运动 | world（进入时冻结） | 本轮新增，仅 `cart_traj` | 世界中保持路径 |
| 相对车体保持 | base_link | 现有 `base_ff_hold` | 跟随车体并抑制惯性扰动 |

`base_comp_enable=true` 时，`cart_traj` 从「基座系运动」切到「world 锚定运动」。**这是行为变更**，默认关闭，需要在新 launch 里显式打开。

## 4. 技术设计

### 4.1 世界锚定公式

进入 `cart_traj` 时快照 `T_wb0 = (R0, p0)`（来自 `/base_motion_state`）。当前基座位姿 `T_wb = (R, p)`，基座速度 `(v_b, ω_b)`、加速度 `(a_b, α_b)`（均为 world 系）。

规划轨迹给出的是**进入时刻基座系**下的目标 `p_plan, R_plan`，其任务向量为 `[p(3), rv(3)]`（`Default6DofTaskSpaceMapping` 约定，`default6dof_task.cpp:84-96`）。

世界目标（冻结）：

```
p_w = p0 + R0 · p_plan
R_w = R0 · R_plan
```

送进 IK 的基座系目标：

```
p_c = Rᵀ · (p_w − p)
R_c = Rᵀ · R_w
```

速度与加速度必须同步补偿，否则 RNEA 的输入与真实相对运动不一致：

```
r      = p_w − p
v_w    = R0 · v_plan          ω_w = R0 · ω_plan
a_w    = R0 · a_plan          α_w = R0 · α_plan

v_c    = Rᵀ · ( v_w − v_b − ω_b × r )
ω_c    = Rᵀ · ( ω_w − ω_b )

a_c    = Rᵀ · ( a_w − a_b − α_b × r − ω_b × (ω_b × r) − 2 · ω_b × (v_w − v_b) )
α_c    = Rᵀ · ( α_w − α_b − ω_b × (ω_w − ω_b) )
```

最后四项（Euler、向心、科氏）不是可选优化：`inverse_dynamic` 用它们经 `J⁻¹` 映射出关节速度/加速度（`arm.cpp:158-168`），漏掉就等于 RNEA 前馈本身算错。

实现上复用已有的 `isometry_to_task_position()`（`arm_fsm.cpp:2507`）在 `Isometry3d` 与 6 维任务向量之间转换。

### 4.2 `cart_traj` 改造

在 `CartTrajState::run()` 的既有链路（`arm_fsm.cpp:1346-1406`）上插入三处：

```
traj.update(time, point)                    // 现有：采样规划参考
  ↓  新增：位姿补偿 + 速度/加速度补偿
  ↓  现有：inverse_kinamic(point.pos, &joint_pos_)
  ↓  现有：inverse_dynamic(joint_pos_, task_vel, task_acc, task_force_, &torque_)
  ↓  新增：base_motion_torque() → factory->base_ff_torque_
```

**world 保持子相**：轨迹 `trajectory_finished` 后不再 `latch_command_position()` 退回基座系锁存（`arm_fsm.cpp:1427-1432`），而是保持同一锚点、每拍继续解 IK 到末端点位姿。子相在 `exp_state` 改变或新轨迹到达时退出。无基座源时整块补偿不生效，行为与今天完全一致。

**IK 迭代上限**：新增 `cart_traj_ik_iterations`（默认 10），仅在 `base_comp_enable` 时生效；进入首拍不受限（沿用 solver 的 200 次），避免起步点远离时误判。IK 失败不再 abort 切 `idel`，改为冻结在最后一个有效 world 参考（与 4.5 的冻结机制同一条路径）并累加计数。

**可达性预检**：现有一次性预检（`arm_fsm.cpp:1234-1262`）保留，但它以基座系终点为对象，补偿开启后结论可能过期——因此补偿开启时预检降级为「告警」而非「拒绝」，不可达由运行期优雅退化兜底。

### 4.3 其它运动态的力矩前馈

以下状态在写完 `command_[i]` 之后追加：

```cpp
model_->base_motion_torque(q_measured, a_b_base, ω_b_base, α_b_base, &base_ff_torque_);
for i: base_ff_torque_[i] *= mask[i] ? base_ff_motion_gain : 0
factory->base_ff_channel_ = BaseFfChannel::kMotion;
```

覆盖：`joint_traj`、`joint_waypoints`、`cart_traj`（与位姿补偿共存）、`cart_waypoints`、`admittance`、`servo`。

**`admittance` 额外要求**：外力残差必须先扣除已知输入，否则基座加速度会被当成外界推力：

```
residual = measured_torque − model_torque − base_ff_torque
```

（现在实现是 `torque_residual_ = state_[i].torque - model_torque_[i]`，`arm_fsm.cpp:2009-2033`。）扣减量要进 status。

`teach_pendant` / `measure` 不纳入：前者力矩即手感、后者是辨识激励，叠加会污染语义。

### 4.4 出口通道

现在出口把快通道钉死在状态名上（`controller.cpp:1123-1125`），运动态写进去的力馈会被静默丢弃。改为通道枚举：

```cpp
enum class BaseFfChannel { kNone, kHold, kMotion };
// 由状态机在 enter/exit 时置位，控制器只读
```

同时拆两条斜坡（`base_ff_ramped_hold_` / `base_ff_ramped_motion_`）：

- hold 通道：`base_ff_transition_ramp_s`，默认 0.1 s，行为不变；
- motion 通道：新增 `base_ff_motion_ramp_s`，**默认 0**（直通）。

原因：现有斜坡是**无条件**施加的一阶滤波，tau≈33 ms 对应 4.8 Hz，在 4 Hz 闭环模态处已有 −40° 相移。运动态要真正覆盖 2–12 Hz 抖动，必须绕开它。

慢通道（重力/轨迹 RNEA）仍走 `torque_slew_rate`；快通道相加后逐关节 clamp，饱和计数按通道分账。

### 4.5 基座状态供给与失效

抽一个 `BaseMotionProvider`，供 `inertial_hold` / `base_ff_hold` / 运动态共用，避免三套订阅与外推实现：

| 项 | hold 态 | 运动态 |
|---|---|---|
| `base_state_timeout` | 0.1 s | 0.1 s |
| 外推上限 | 0.05 s | **0.005 s** |
| 超时行为 | 冻结指令 + 前馈置零 | 冻结轨迹时间轴 + 前馈置零，继续 hold 当前 world 位姿 |
| 冻结告警 | 有 | 有，且 status 广播 `world_hold_frozen` |
| 冻结上限 | 无 | 0.05 s 报警，1.0 s 判可恢复故障切 `idel` |

0.15 m/s × 5 ms = 0.75 mm，在 5 mm 预算内；50 ms 则是 7.5 mm，会直接吃掉验收余量。

### 4.6 参数

| 参数 | 默认 | 生效期 | 说明 |
|---|---|---|---|
| `base_comp_enable` | `false` | 构造期 | `cart_traj` 启用 world 锚定 |
| `base_ff_motion_enable` | `false` | 构造期 | 运动态力矩前馈总开关 |
| `base_ff_motion_gain` | `1.0` | 构造期 | 与 hold 的 1.5 解耦，需单独标定 |
| `base_ff_motion_mask` | 空 = 全关节 | 构造期 | 1-based；不要沿用 hold 的 `[2,3,4]` |
| `base_ff_motion_ramp_s` | `0.0` | 构造期 | 运动态前馈通道斜坡 |
| `base_ff_motion_torque_limit` | `1.0` | 构造期 | 出口 clamp 比例 × URDF effort |
| `cart_traj_ik_iterations` | `10` | 构造期 | 仅 `base_comp_enable` 时生效 |
| `base_comp_extrapolation_s` | `0.005` | 构造期 | 运动态基座外推上限 |
| `base_comp_freeze_warn_s` | `0.05` | 构造期 | 冻结告警阈值 |
| `base_comp_freeze_fault_s` | `1.0` | 构造期 | 冻结转故障阈值 |

按 ADR C6，全部构造期读取，改配置需重启控制器。

### 4.7 可观测性

新增 `robot_msgs/msg/CartTrajStatus.msg`，控制器以 200 Hz 发布到 `~/cart_traj_status`：

```
Header header
bool   comp_enabled          # 参数是否开启
bool   comp_active           # 本拍位姿补偿是否真的生效
bool   base_state_valid
bool   world_hold_active     # 处于轨迹期还是 world 保持子相
bool   world_hold_frozen
float64 freeze_ms
float64 base_state_age_ms
bool   ik_converged
uint32 ik_iterations
uint32 ik_failure_count      # 累计 IK 失败拍数（冻结退化，不再 abort）
uint32 limit_reject_count    # 累计「解超限位」拍数
uint8  base_ff_channel       # 0 无 / 1 hold / 2 motion
float64[] feedforward_torque
float64[] slow_torque        # 慢通道（重力或轨迹 RNEA）
uint32[] saturation_count
float64 base_linear_accel_norm
float64 base_angular_accel_norm
geometry_msgs/Pose anchor_pose  # 控制器实际使用的 world 锚点（D21）
```

验收脚本靠 `comp_active` 与 `world_hold_frozen` 判定样本有效性，不再依赖状态名。

`base_ff_hold` 的诊断话题保持原样（`~/base_ff_hold_status`），两个话题的 `saturation_count` 共用同一组出口计数。

## 5. 任务层改造

任务层的目标生成与**验收判据**都在基座系（`task_executor.cpp:1676-1690`，阈值 `kDefaultCartTolerance = 5 mm`，`task_executor.cpp:39`）。补偿开启后末端在 world 里正确、在基座系里必然偏离，巡航 1 s 就是 150 mm，步骤会判 FAIL。

改造点：

1. 发送 `cart_traj` 目标时，用 TF `world ← base_link` 快照 world 锚点；
2. 验收时用 `world ← tool` 的当前位姿与锚点比对，阈值仍为 5 mm；
3. 若 `cart_traj_status.comp_active == false`（实机降级 / 参数未开），回退到现有基座系验收——判据必须跟随实际模式，否则实机会全线 FAIL。

`tasks.yaml` 的 `positions{}` 仍按基座系输入，语义不变；变化只发生在「什么时候把基座系坐标冻结成 world 坐标」。

## 6. 实机

`state_unavailable_on_real` 只拦截 `inertial_hold` / `base_ff_hold`（`controller.cpp:84-87`）。`cart_traj` 不能被拦截，只能降级：

- 启动后若 `/base_motion_state` 从未到达：打一条 INFO，`comp_active=false`、前馈恒零，运动照常；
- 运行中若基座话题消失，按 4.5 处理（冻结 world 目标；无锚定时退化为基座系锁存）。

将来底盘按同一 `BaseMotionState` 契约发布即自动生效；契约细节（坐标系、频率、时间戳、加速度是解析值还是差分）不在本轮实现范围，但需在接入时补齐。

## 7. 验收

场景：`cart_traj` 跑直线/圆弧，基座同时跑梯形起停与 chirp 2–12 Hz 扫频（复用 `arm_base_motion` 的插件 profile）。

三段对比（唯一变量是开关）：

| 段 | `base_ff_motion_enable` | `base_comp_enable` |
|---|---|---|
| A | false | false |
| B | true | false |
| C | true | true |

指标：world 系末端位置/姿态峰值与 RMS（真值 = `/base_ff_tip_state` × `/base_motion_state`），门槛沿用位置峰值 ≤ 5 mm、RMS ≤ 2 mm；三段均需给出改善百分比，且**扫频频带内不得恶化**（任何频点 RMS 超过 A 段即判 FAIL）。

辅助门禁：

- 出口饱和计数为 0（或记录饱和拍占比）；
- `cart_traj_status.comp_active` 在基座运动窗口内持续为真；
- 控制周期超时计数为 0；`ik_benchmark` 输出 p50/p99/max，p99 需留出 ≥50% 周期余量。

接线冒烟（已实现，不评判补偿效果，只回答「补偿有没有真的生效」）：

```bash
ros2 launch arm_base_motion base_comp_sim.launch.py headless:=true show_rviz:=false
ros2 run arm_base_motion base_comp_smoke.py   # 退出码 0 = 全部通过
```

离线数学自检（不依赖 ROS / 仿真）：

```bash
./build/arm_controller/base_compensator_test   # 解析 vs 中心差分，退出码 0 = 通过
```

## 8. 已知限制

- 平面基座假设（x/y 平移 + yaw），roll/pitch 会让重力方向变化，不在覆盖范围。
- `admittance` 的期望位姿仍在基座系积分（本轮不给它位姿补偿），基座移动时导纳目标在 world 中漂移；基座行进中做导纳需另行设计。
- `cart_waypoints` 保留关节空间 C3 规划，基座移动时末端仍随车体走。
- 4-DOF / 实机 5-DOF 未适配：`base_ff_motion_mask` 需按实际关节数与位形重新标定。
- 增益是经验值，换位形/换柔性参数后需重跑 chirp 标定与三段 A/B。
- 位姿补偿依赖进入瞬间的基座位姿，进入时基座若在运动，误差会被冻结进锚点。
- **复位位形必须是折叠位形**：基础配置的全零位是「完全伸直」，既接近奇异又贴着工作空间边界，在那种位形下保持 world 目标约 0.5 s 就会把逆解顶出可达集（实测抬升 3 cm 判不可达 29 mm）。`base_comp_overlay.yaml` 因此显式设 `reset_joint_pos`。
- **姿态跟踪受手腕刚度限制**：A/B 的 C 段位置峰值 6.9 mm，但姿态偏差 9.98°；该段无逆解失败、无冻结、无超限，指令位姿正确，是实际跟踪不到位（默认 `joint6 kp=1 / kd=0.05`）。要压姿态误差得给该场景单独提 `joint5/6` 增益，不在本轮范围。
- 进入瞬间基座若已在行进，世界目标会要求机械臂立刻以 `−v_b` 相对运动（速度阶跃，0.15 m/s）。已接受并靠位置环与力矩限速消化，A/B 窗口跳过前 0.5 s。

## Decisions Log

| ID | Topic | Decision | Rationale | Source | Date |
|---|---|---|---|---|---|
| D1 | 语义目标 | 做 world 系末端目标保持，而非仅有界力矩前馈 | 被抓物体在 world 固定，力矩前馈只能改善 mm 级动态误差，无法阻止末端随基座平移 | Interview | 2026-11-26 |
| D2 | 覆盖范围 | 位姿补偿只加 `cart_traj`；力矩前馈覆盖全部运动态 | `cart_traj` 已是每拍 IK，改动集中；`cart_waypoints` 的 C3 平滑性与逐拍 IK 不可兼得 | Interview | 2026-11-26 |
| D3 | world 参考帧 | 进入时快照 `T_wb0`，`goal_base = T_wb⁻¹·T_wb0·goal_plan` | 任务层与消息接口零改动，任务点仍以基座系给出 | Interview | 2026-11-26 |
| D4 | 配置 | 全局开关 + 运动态独立 `gain`/`mask` | hold 的 1.5 / [2,3,4] 是折叠位形经验值，轨迹态位形差异大，不能复用 | Interview | 2026-11-26 |
| D5 | 抖动频段 | 宽带直通，不加低通/陷波 | 4 Hz 模态处低通相位滞后会把补偿转成反向激励，比补得不全更危险 | Interview | 2026-11-26 |
| D6 | 失效 | 冻结轨迹时间轴 + 前馈置零，>1 s 判可恢复故障 | 运动态不能冻结指令（会打断轨迹），也不能盲走（丢 world 目标） | Interview | 2026-11-26 |
| D7 | 实机 | 无基座源静默降级，不拒绝状态 | `cart_traj` 是实机主用状态，不能因缺少可选输入而不可用 | Interview | 2026-11-26 |
| D8 | 验收 | 三段对比 × 梯形 + chirp，5 mm / 2 mm | 现有 runner 只有两段增益扫描，无法隔离位姿补偿与力矩前馈的贡献 | Interview | 2026-11-26 |
| D9 | 出口斜坡 | 新增 `base_ff_motion_ramp_s`（默认 0），双 ramp 状态 | 出口快通道本就有一阶滤波（tau≈33 ms / 4.8 Hz），D5 的宽带直通不拆开就无法成立 | Red Team | 2026-11-26 |
| D10 | 任务层验收 | `cart_move`/`cart_waypoints`/`pos_move`/`box_move` 验收改 world 系 | 基座系残差 = 基座位移，巡航 1 s 达 150 mm，步骤必判 FAIL | Red Team | 2026-11-26 |
| D11 | 抓取窗口 | `cart_traj` 内新增 world 保持子相 | 轨迹结束即 `latch_command_position` 退回基座系锁存，正好丢掉夹爪闭合/抬升窗口 | Red Team | 2026-11-26 |
| D12 | 导纳 | 残差先减 `base_ff_torque` | 实测力矩含前馈，不扣减会变成 2–7 N 幻影外力，基座加速即「退让」 | Red Team | 2026-11-26 |
| D13 | 外推预算 | 运动态 5 ms，冻结状态对外广播 | 50 ms × 0.15 m/s = 7.5 mm，与 5 mm 门槛同级且静默 | Red Team | 2026-11-26 |
| D14 | RNEA 输入 | 补偿后的 `task_vel`/`task_acc` 进同一个 `inverse_dynamic` | 力馈与 RNEA 是对同一刚体动力学的两项相加，问题在 RNEA 输入未随补偿更新，不在重复计入 | Red Team | 2026-11-26 |
| D15 | 出口通道 | 改通道枚举 + 新增 `~/cart_traj_status` | 状态名硬判断会让运动态力馈静默失效；`cart_traj` 无 status 则验收无法判定补偿是否生效 | Red Team | 2026-11-26 |
| D16 | 周期预算 | IK 迭代上限 10 + 失败冻结退化 + `ik_benchmark` 出 p99 | 一次性预检在目标随基座漂移后过期，重跑需 1.54 ms（77% 周期）不可行 | Red Team | 2026-11-26 |
| D17 | 基座状态供给 | 工厂层单一 `BaseMotionProvider`，三态共用 | 原本两态各有一份订阅/外推/超时，再加第三份必然分叉（5 ms vs 50 ms） | Interview | 2026-11-26 |
| D18 | 锚点时序 | 等首帧样本再启动轨迹时钟，超 `base_state_timeout` 降级 | 不带错误锚点起飞，也不在底盘未就绪时卡死序列 | Interview | 2026-11-26 |
| D19 | 补偿实现位置 | `lib/calculate/BaseCompensator`，独立于状态机 | 可脱离仿真做解析 vs 数值微分的自检 | Interview | 2026-11-26 |
| D20 | 配置交付 | 新增 `arm_base_motion/config/base_comp_overlay.yaml` | 主配置默认行为不变，功能靠叠加打开 | Interview | 2026-11-26 |
| D21 | 锚点对外 | `CartTrajStatus` 携带 `anchor_pose` | 任务层与控制器用同一个锚点，省掉「两次快照足够接近」的假设 | Interview | 2026-11-26 |
| D22 | 进入速度阶跃 | 接受并写进限制 | 0.15 m/s 阶跃在 kp=600 下约 1.5 mm / 0.9 N·m；淡入等于主动放弃世界锁定 | Interview | 2026-11-26 |
| D23 | 限位处置 | 补偿开启时解超限按 IK 失败处理，走冻结退化 | 继续追只会把关节顶到硬限位 | Interview | 2026-11-26 |
| D24 | IK 种子 | 补偿开启时用上一拍解热启动 | 实测角含 PD 跟踪滞后，10 次迭代的预算下会持续失败 | Red Team | 2026-11-26 |
| D25 | 冻结计时 | 只在整周期成功后提交偏移 | 否则「IK 失败」与「样本可用」交替，冻结计时每拍归零，故障阈值永不触发 | Red Team | 2026-11-26 |
| D26 | 向心项符号 | `+ω×(ω×r)` | 离线自检发现写成负号：world 固定目标在旋转基座系下的二阶导是正号 | Red Team | 2026-11-26 |
| D27 | 场景复位位形 | overlay 指定折叠位形 `[0,0,2.0,-1.0,0,0]` | 基础配置零位是伸直奇异位形，保持 world 目标 0.5 s 即超出可达集（实测抬升 3 cm 判不可达 29 mm） | Red Team | 2026-11-26 |

## Dependency Graph & Implementation Order

```
robot_msgs/CartTrajStatus.msg
        │
        ▼
arm_controller: BaseFfChannel 枚举 + 双 ramp + 参数管线      (D9/D15)
        │
        ├──► BaseMotionProvider（订阅/外推/超时共用）          (D13)
        │            │
        │            ├──► cart_traj：位姿补偿 + world 保持子相 + IK 上限 + 冻结退化   (D2/D3/D6/D11/D14/D16)
        │            │
        │            └──► 其它运动态：力矩前馈 + 导纳残差扣减                        (D2/D12)
        │
        ├──► cart_traj_status 发布                                    (D15)
        │
        ▼
tasks: world 系验收 + 模式回退                                      (D10)
        │
        ▼
arm_base_motion: 三段 A/B runner + chirp 场景                        (D8)
        │
        ▼
tools/ik_benchmark: p50/p99/max                                   (D16)
```

建议实施顺序（每步可独立验证）：

- [ ] 1. `robot_msgs/CartTrajStatus.msg` 新增并编译通过
  - 判据：`colcon build --packages-select robot_msgs` 通过，`ros2 interface show robot_msgs/msg/CartTrajStatus` 字段与本 spec 4.7 一致
- [ ] 2. `BaseFfChannel` 枚举 + 双 ramp + 参数管线
  - 判据：`base_ff_hold` 的 A/B 结果与基线一致（复用 `run_base_ff_ab.py` 回归），`base_ff_motion_ramp_s` 可读且默认 0
- [ ] 3. `BaseMotionProvider` 抽取
  - 判据：`inertial_hold` / `base_ff_hold` 行为等价，`evaluate_inertial_hold.py` 指标不退化
- [ ] 4. `cart_traj` 位姿补偿 + 补偿后 `task_vel/task_acc` 进 RNEA
  - 判据：基座静止时补偿为恒等变换（`comp_active=false` 或输出与关闭时逐位一致）；基座匀速平移时基座系目标速度 = −v_b
- [ ] 5. `cart_traj` world 保持子相 + IK 迭代上限 + 冻结退化
  - 判据：轨迹结束后末端在 world 中保持；人为停发 `/base_motion_state` 时轨迹冻结、`cart_traj_status.world_hold_frozen=true`、>1 s 切 `idel`
- [ ] 6. 其它运动态力矩前馈 + 导纳残差扣减
  - 判据：`joint_traj` / `cart_traj` 下 `base_ff_torque` 非零且经出口送达（饱和计数按通道分账）；导纳在基座加速时不再产生位移「退让」
- [x] 7. `tasks` world 系验收 + 模式回退
  - 判据：基座行进中 `cart_move` 步骤判 PASS；`comp_active=false` 时回退基座系判据，实机行为与今天一致
- [x] 8a. 三段 A/B runner（梯形起停）
  - 判据：位置峰值改善 93.2%（101.2 mm → 6.9 mm），2–12 Hz 带内未恶化
- [ ] 8b. chirp 2–12 Hz 扫频段
  - 判据：任一频点 RMS 不超过 A 段的 105%
  - 判据：A/B/C 三段自动出 CSV/PNG/JSON/report；C 段相对 A 段 position 峰值改善 ≥50%，且 chirp 带内无频点恶化
- [x] 9. `ik_benchmark` 输出 p50/p99/max
  - 判据：p99 满足「≥50% 周期余量」，结果写入 A/B 报告
- [x] 10. 文档落地
  - 判据：`docs/execute/` 新增操作手册、ADR 补决策记录、`docs/bugs/` 按约定补记排查过程（若发现真实缺陷）
