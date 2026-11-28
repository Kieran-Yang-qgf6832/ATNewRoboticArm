# 融合 `idel` 与 `base_ff_hold`：只保留 `idel`

- 状态：已实现并验收（2026-11-27）
- 日期：2026-11-27
- 基线提交：`011d733`
- 访谈状态文件：[`.spec-merge-idle-base-ff-hold.interview.json`](.spec-merge-idle-base-ff-hold.interview.json)

## 1. 问题与背景

`base_ff_hold` 与 `idel` 的底层锁位控制律高度重复：两者都进入时锁存当前关节角，位置指令固定，速度指令为 0，叠加重力前馈，`ki=0`。差异只有 `base_ff_hold` 额外读取 `/base_motion_state`，把基座线/角加速度经扩展 RNEA 映射成关节力矩前馈，并写入独立快通道。

在基座静止或基座状态不可用时，`base_ff_hold` 自然退化为纯重力锁位，与 `idel` 行为等价。维护两个状态会让 FSM 词汇表、诊断消息、参数、launch、A/B 脚本和文档都出现重复。

本规格决定：**删除独立状态 `base_ff_hold`，把其能力融合进 `idel`，最终 FSM 只保留 `idel` 作为静态保持/安全回退态**。

## 2. 目标与非目标

### 目标

1. FSM 不再注册 `base_ff_hold`；静态锁位只保留 `idel`。
2. `idel` 在基座状态可用且非实机时具备原 `base_ff_hold` 的基座加速度力矩前馈能力。
3. 基座静止、无 `/base_motion_state`、断流、`real_mode` 时，`idel` 稳定退化为纯重力锁位。
4. 旧 `base_ff_hold` 状态名、参数名、诊断消息/话题和工具链命名全部迁移为 `idel_ff_*` / `IdelStatus`。
5. 保持 A/B 与标定工具可复现原前馈效果。

### 非目标

- 不改变 `inertial_hold` 的 world 位姿保持语义。
- 不改变 `cart_traj` 的 world 锚定与 world 保持子相。
- 不改变运动态基座前馈 `base_ff_motion_*` 的命名；该通道属于 `joint_traj/cart_traj/servo/admittance`，不是本次 hold 通道。
- 不新增实机基座源可信性校验；未来接入底盘另行设计。
- 不新增历史 rosbag / 外部监控的兼容读取层。

## 3. 用户与使用场景

| 场景 | 期望行为 |
|---|---|
| 普通停机 / 用户 stop | `idel` 锁当前关节角，重力补偿；按正常入口等 N 拍有效基座样本后恢复 FF |
| 仿真基座运动 + 弹性关节 | `idel` 在原 `base_ff_hold` 场景下抑制起停/转向振荡 |
| 基座静止 | `idel` 中前馈因加速度为 0 自然退化为纯重力锁位 |
| 无 `/base_motion_state` | `idel` 仍可进入，只做重力锁位，仅启动一条 INFO 后静默 |
| 曾收到基座状态后断流 | `idel` 立即关闭前馈，低频 WARN/ERROR，继续重力锁位 |
| 实机 `real_mode` | `idel` 永久禁用基座前馈，只做重力锁位 |
| 故障/安全保持回退 `idel` | 先清快通道并做一拍纯重力保持；连续 3 拍有效且低加速度后才启用 FF |
| `test_torque` 符号自检 | 只验证 `test_torque` 本身；静止基座，FF 仅作背景诊断 |

## 4. 控制语义

### 4.1 `idel` 的统一目标

`idel` 继续表示“就地保持”：

- 进入时锁存当前实测关节角到 `hold_position_`；
- `command.position = hold_position_`；
- `command.velocity = 0`；
- `command.torque = 重力前馈 + test_torque 脉冲（如有）`；
- `command.kp/kd = default_kp/default_kd`，`command.ki = 0`；
- 不做 IK，不追 world 目标；
- 末端随车体运动是预期行为，不视为误差。

### 4.2 基座前馈启用条件

`idel` 的基座前馈同时满足以下条件才启用：

1. `real_mode == false`；
2. `/base_motion_state` 曾收到有效首帧；
3. 当前样本未超时；
4. 已完成进入 `idel` 后的重启用流程；
5. 样本中的线/角加速度有限；
6. `idel_ff_gain` 与 `idel_ff_joint_mask` 计算后存在非零输出。

任一条件不满足时：

- `base_ff_torque_` 置零；
- `base_ff_active_ = false`；
- `base_ff_channel_ = kNone`；
- 重力锁位与位置环继续；
- 不拒绝进入 `idel`，不切状态。

### 4.3 进入与重启用流程

进入 `idel` 时：

1. 锁存 `hold_position_`；
2. 清 `base_ff_torque_/active/channel`；
3. 重置重启用计数；
4. 第一控制周期只做纯重力保持；
5. 之后按入口类型恢复 FF：

- **正常入口**（启动、普通切换、用户 stop、A/B）：连续 3 拍基座状态有效即可启用 FF；
- **安全回退入口**（`apply_safe_hold_and_idel()` 触发）：连续 3 拍有效，且线加速度 `<0.05 m/s²`、角加速度 `<0.05 rad/s²`，才启用 FF。

安全回退入口由工厂的一次性标志 `pending_safe_idel_entry` 标识：由 `apply_safe_hold_and_idel()` 置位，`IDELState::enter()` 消费并清除。不能靠 `last_state` 或旧状态 `fault_stage` 推断，因为前者会误伤正常 stop，后者覆盖不到非 FSM `run()` 失败路径。

N 与阈值是内部常量，不新增 ROS 参数。用户主动 stop 不设置安全回退标志，因此不会被低加速度门禁误伤。

### 4.4 与 `test_torque` 的关系

- `test_torque` 允许与基座前馈叠加；
- 符号自检只验证 `test_torque` 单独符号，默认在静止基座进行；
- 基座前馈只是背景诊断，不参与符号自检判据；
- `idel` 加入 `state_owns_torque_feedforward()`，`command.torque` 不受 `torque_slew_rate` 改写；
- `IdelStatus.gravity_torque` 只填纯重力 RNEA 结果，不把 `test_torque` 算入重力；
- `test_torque` 是否有分量只在日志中记录，不新增消息字段。

### 4.5 出口通道

`BaseFfChannel` 改为：

```cpp
enum class BaseFfChannel : int {
    kNone = 0,
    kIdle = 1,
    kMotion = 2,
};
```

- `kIdle` 只由 `idel` 的基座前馈写入；
- `kMotion` 继续由 `joint_traj/cart_traj/servo/admittance` 的运动态前馈写入；
- 两条通道互斥，各自 ramp；
- `CartTrajStatus.base_ff_channel` 注释同步为 `0 无 / 1 idle / 2 motion`。

### 4.6 出口清理

采用双保险：

1. `IDELState::exit()` 清 `base_ff_torque_`、`base_ff_active_`、`base_ff_channel_`；
2. 控制器出口按当前状态 gate 通道：
   - `current_state == idel && channel == kIdle`：才把 `base_ff_torque_` 作为 idle ramp 目标；
   - 运动态且 `channel == kMotion`：才作为 motion ramp 目标；
   - 其它组合视为非法残留：清 `base_ff_torque_/active/channel` 并 WARN。

`clear_motion()` 不能只认 `kMotion`；需覆盖非法/残留通道。

## 5. 参数与诊断

### 5.1 新参数集合

删除旧 hold 参数名，改为：

| 新参数 | 旧参数 | 说明 |
|---|---|---|
| `idel_ff_gain` | `base_ff_gain` | 前馈总增益 |
| `idel_ff_joint_mask` | `base_ff_joint_mask` | 1-based 关节掩码 |
| `idel_ff_torque_limit` | `base_ff_torque_limit` | 出口 clamp 比例 × URDF effort |
| `idel_ff_transition_ramp_s` | `base_ff_transition_ramp_s` | 进出 hold 通道斜坡 |
| `idel_ff_max_resonance_hz` | `base_ff_max_resonance_hz` | 报告用共振上限 |

全部仍为构造期读取，改配置必须重启控制器。

`idel_ff` 继续沿用 `base_motion_topic`、`base_state_timeout`、`inertial_hold_max_extrapolation`，不新增外推参数。`base_ff_motion_*` 不属于本次迁移范围，继续保留。

`IdelStatus.base_ff_gain` 字段名作为 A/B 兼容例外保留；其语义是当前生效的 `idel_ff_gain`。

### 5.2 新消息

删除 `robot_msgs/msg/BaseFfHoldStatus.msg`，新增 `robot_msgs/msg/IdelStatus.msg`。

消息类型改名、话题改为 `~/idel_status`，但字段沿用旧字段名：

```text
std_msgs/Header header
float64[] feedforward_torque
float64[] gravity_torque
uint32[] saturation_count
bool base_state_valid
bool feedforward_active
float64 base_ff_gain
float64 max_resonance_hz
float64 base_linear_accel_norm
float64 base_angular_accel_norm
```

`base_ff_gain` 字段名保留，以最小改动兼容 A/B 脚本；其语义是“当前生效的 `idel_ff_gain`”。

## 6. FSM 与状态注册

### 6.1 删除项

- 删除 `BaseFfHoldState` 类声明与实现；
- 删除 `register_fsm(std::make_unique<BaseFfHoldState>("base_ff_hold", this))`；
- 删除 `state_unavailable_on_real()` 中的 `"base_ff_hold"`；
- 删除旧 `base_ff_hold_status` 发布器、定时器、`StatusSample`、`cache_status()`、`publish_status()`。

### 6.2 `idel` 新增职责

`IDELState` 获得：

- `BaseMotionProvider` 样本读取；
- 基座状态超时/外推参数；
- `idel_ff_*` 参数；
- 扩展 RNEA 调用；
- 快通道写；
- `IdelStatus` 发布；
- 重启用计数与加速度阈值判定；
- `exit()` 快通道清理。

`IDELState::run()` 不得因基座状态不可用返回 false；失败只关闭 FF。

### 6.3 `exp_state` 校验

硬删除后，未知 `exp_state=base_ff_hold` 不能再触发 FSM Fatal。

- 参数回调校验 `exp_state` 是否属于已注册状态集合；
- 启动参数同样校验；
- 运行时未知值：返回 `result.successful=false + reason`，同时把 `exp_state_name` 设为 `idel` 并 WARN；调用方看到失败，机械臂不会继续留在运动态；
- 启动时未知值：WARN 后设为 `idel`；
- 不新增 `base_ff_hold` 内部别名，不注册空壳状态。

## 7. real_mode 策略

- `real_mode == true` 时 `idel` 永久禁用基座前馈；
- 无论是否收到 `/base_motion_state`，实机 `idel` 只做重力锁位；
- 未来实机接入底盘后，需新增独立参数显式放开，本轮不做。

## 8. 工具链与文档迁移

### 8.1 文件重命名

| 旧文件 | 新文件 |
|---|---|
| `src/arm_base_motion/config/base_ff_overlay.yaml` | `src/arm_base_motion/config/idel_ff_overlay.yaml` |
| `src/arm_base_motion/config/base_ff_calibrate_overlay.yaml` | `src/arm_base_motion/config/idel_ff_calibrate_overlay.yaml` |
| `src/arm_base_motion/launch/base_ff_sim.launch.py` | `src/arm_base_motion/launch/idel_ff_sim.launch.py` |
| `src/arm_base_motion/launch/base_ff_ab.launch.py` | `src/arm_base_motion/launch/idel_ff_ab.launch.py` |
| `src/arm_base_motion/launch/base_ff_calibrate.launch.py` | `src/arm_base_motion/launch/idel_ff_calibrate.launch.py` |
| `src/arm_base_motion/scripts/base_ff_eval.py` | `src/arm_base_motion/scripts/idel_ff_eval.py` |
| `src/arm_base_motion/scripts/run_base_ff_ab.py` | `src/arm_base_motion/scripts/run_idel_ff_ab.py` |
| `src/arm_base_motion/scripts/compare_base_ff_ab.py` | `src/arm_base_motion/scripts/compare_idel_ff_ab.py` |

同步更新：

- `src/arm_base_motion/CMakeLists.txt` 的 `install(PROGRAMS ...)`；
- launch 间的 `IncludeLaunchDescription` 文件路径；
- `ros2 run` 命令名；
- 报告标题与 JSON 字段名；
- `base_comp_overlay.yaml` 中旧 hold 参数名；
- `docs/execute/README.md`、`docs/execute/11-基座运动前馈.md` 等索引。

历史 `docs/execute/base_ff_hold/` 归档到 `docs/execute/legacy/base_ff_hold/`，标题注明“旧状态名 `base_ff_hold` 的历史报告”。

### 8.2 命名扫描门禁

迁移完成后按**完整名称**扫描活跃引用：

- 禁止状态名：`base_ff_hold`；
- 禁止话题：`~/base_ff_hold_status`；
- 禁止旧 hold 参数：`base_ff_gain`、`base_ff_joint_mask`、`base_ff_torque_limit`、`base_ff_transition_ramp_s`、`base_ff_max_resonance_hz`；
- 禁止消息类型：`BaseFfHoldStatus`。

显式豁免：`base_ff_motion_*`、`/base_ff_tip_state`、`/base_ff_elastic_joints`、`IdelStatus.base_ff_gain` 字段。允许残留的位置仅限 `docs/execute/legacy/base_ff_hold/`、ADR/bug 历史记录和本规格的说明文字。

## 9. 测试与验收

### 9.1 构建与静态检查

- `colcon build` 全工作区通过；
- `ros2 interface show robot_msgs/msg/IdelStatus` 字段与第 5.2 节一致；
- 命名扫描通过；
- `BaseFfHoldStatus.msg` 已从 CMake 移除。

### 9.2 无基座源等价回归

场景：不发布 `/base_motion_state`，`exp_state=idel`。

判据：

- `idel` 正常进入；
- command.position 锁在进入时关节角；
- command.velocity = 0；
- command.torque = 纯重力前馈；
- `base_ff_torque_` 全 0；
- `base_ff_channel_=kNone`；
- 启动后只出现一条 INFO，无持续 ERROR；
- 与旧纯重力锁位行为一致。

### 9.3 A/B 回归

场景：复用原串联弹性场景，基座梯形起停；唯一变量为 `idel_ff_gain=0` 与 `gain=1.5`。

判据：位置峰值、位置 RMS、姿态峰值、姿态 RMS 四项均相对基线改善 ≥50%，且：

- 报告/JSON/PNG 使用新命名；
- 诊断来自 `~/idel_status`；
- `base_ff_channel` 在 `idel` 前馈窗口内为 1；
- 出口饱和计数可观测。

### 9.4 失效与清理回归

- `idel` 中曾收到基座状态后停发：前馈关闭，重力锁位继续，低频告警；
- 从 `idel` 切到 `joint_traj/cart_traj`：三件套清零，无 FF 残留；
- `exp_state=base_ff_hold`：参数回调拒绝 + WARN，保持/回退 `idel`，不触发 Fatal/停链；
- `real_mode=true` 且人为发布基座状态：`idel_ff` 仍关闭；
- 故障后回 `idel`：第一拍纯重力保持，重启用条件满足后才启用 FF。

### 9.5 `test_torque` 回归

- 静止基座下发送短脉冲；
- `command.torque` 达到请求值，不受 `torque_slew_rate` 削减；
- 日志标明 `test_torque` 与当前 FF 背景；
- `IdelStatus.gravity_torque` 不包含脉冲。

## 10. 已知限制

- `idel` 常驻后，即使 FF 关闭，也仍会调用扩展 RNEA 并以 200 Hz 发布诊断；本轮不优化实时开销。
- 历史 rosbag 与外部监控若订阅 `~/base_ff_hold_status` 或使用旧字段名，需要自行改造；本轮不提供转换脚本。
- `IdelStatus` 不发布 `test_torque_active/value`；符号自检的可观测性只依赖日志。
- 全面文件重命名必须人工核对 CMake install、launch 引用与 `ros2 run` 命令名，自动化构建不一定覆盖运行期路径。

## Decisions Log

| ID | Topic | Decision | Rationale | Source | Date |
|---|---|---|---|---|---|
| D1 | 启用条件 | 基座状态可用即在 `idel` 启用 FF；无源/超时静默关闭前馈并保留重力锁位 | 基座静止时加速度为 0，自然等价纯锁位；`idel` 不能因缺少可选输入拒绝进入 | Interview | 2026-11-27 |
| D2 | 兼容策略 | 完全硬删除 `base_ff_hold` 状态名、`base_ff_*` 参数、旧话题/消息，并迁移全部 launch/脚本/文档 | 用户明确要求最后只保留 `idel`，不留兼容层 | Interview | 2026-11-27 |
| D3 | 参数与诊断形态 | 新建 `idel_ff_*` 参数与 `IdelStatus.msg` / `~/idel_status`；删除 `BaseFfHoldStatus.msg` | 保持诊断能力，同时清除旧状态名 | Interview | 2026-11-27 |
| D4 | 工具链迁移 | 工具链全面重命名为 `idel_ff_*`；launch 内切 `exp_state=idel`；历史报告归档 `legacy/base_ff_hold` | 命名一致，避免长期残留旧状态词汇 | Interview | 2026-11-27 |
| D5 | 脉冲共存 | `test_torque` 允许与基座 FF 叠加，但日志/诊断记录两者；由操作者选择静止基座做符号自检 | 保持现有自检工具可用性，同时不掩盖背景前馈 | Interview | 2026-11-27 |
| D6 | 通道枚举 | `BaseFfChannel` 改为 `kNone/kIdle/kMotion`；`CartTrajStatus` 注释同步 | 彻底去掉 `hold` 状态名残留 | Interview | 2026-11-27 |
| D7 | 参数集合 | 保留全套参数并仅改前缀，含 `idel_ff_max_resonance_hz` | A/B 与标定报告字段一一迁移，降低验收改动 | Interview | 2026-11-27 |
| D8 | 验收门禁 | 双重回归：无基座源等价 + 新 A/B 四项 ≥50% 改善 + 无旧名残留 | 同时覆盖行为等价和功能有效 | Interview | 2026-11-27 |
| D9 | 安全回退 | 进入 `idel` 先清 FF 并做一拍纯重力保持；连续有效且低加速度后才重启用 | 避免故障安全态重新注入基座力矩 | Red Team | 2026-11-27 |
| D10 | 出口清理 | `IDELState::exit()` 与控制器出口 gate 双保险清理三件套 | 防止 `kIdle` 通道残留到运动态 | Red Team | 2026-11-27 |
| D11 | 遗留状态名 | `exp_state` 参数回调和启动参数做已注册状态白名单校验；未知值拒绝、WARN、回退 `idel` | 避免过期字符串触发 Fatal 停链 | Red Team | 2026-11-27 |
| D12 | real_mode | `real_mode` 下 `idel_ff` 永久禁用，实机只做重力锁位 | 保留实机安全语义，未来接入底盘再显式放开 | Red Team | 2026-11-27 |
| D13 | 脉冲目标 | 符号自检只验证 `test_torque` 单独符号；FF 仅作背景诊断 | 静止基座下 FF 为 0，叠加验证不成立 | Red Team | 2026-11-27 |
| D14 | 脉冲通道 | `idel` 豁免 `torque_slew_rate`；`test_torque + 重力前馈` 不被削 | 避免短脉冲被限速削减导致符号判断失真 | Red Team | 2026-11-27 |
| D15 | 日志策略 | 区分从未收到基座源与曾收到后断流；前者启动 INFO 后静默，后者低频 WARN/ERROR | 无基座源是正常基线，不应持续 ERROR | Red Team | 2026-11-27 |
| D16 | 状态字段 | `IdelStatus.msg` 沿用旧字段名，保留线/角两个加速度模长 | 保证 A/B 脚本字段可继续读取，加速度诊断不丢失 | Red Team | 2026-11-27 |
| D17 | Minor 风险 | 4 个 minor 红队发现全部接受并记录为已知限制 | 本轮聚焦状态融合与命名迁移，不扩大范围 | Red Team | 2026-11-27 |
| D18 | 交付范围 | 全量实现规格 1-9 | 避免硬删除只做一半导致旧名残留和断链 | Interview | 2026-11-27 |
| D19 | 工作区基线 | 直接在当前工作区实现，不提交/stash/worktree | 保留既有未提交基座前馈工作；本次 diff 与其混合 | Interview | 2026-11-27 |
| D20 | 重启用入口 | 正常入口只看 N 拍有效样本；安全回退才额外要求低加速度 | 防止基座持续运动时 A/B 前馈永不启用 | Interview | 2026-11-27 |
| D21 | 入口识别 | 工厂新增一次性 `pending_safe_idel_entry`，由 `apply_safe_hold_and_idel()` 置位、`IDELState::enter()` 消费 | 比 `last_state`/`fault_stage` 推断更可靠 | Interview | 2026-11-27 |
| D22 | N/阈值 | 使用内部常量 N=3、线/角加速度阈值均 0.05，不新增 ROS 参数 | 覆盖 A/B 和安全回退，限制配置面 | Interview | 2026-11-27 |
| D23 | stop 语义 | 用户主动 stop 不设置安全回退标志 | 正常 stop 可在基座运动时快速恢复 FF | Interview | 2026-11-27 |
| D24 | 字段例外 | 命名扫描禁止参数/状态/话题/消息类型旧名；`IdelStatus.base_ff_gain` 字段保留 | A/B 脚本字段零改动 | Interview | 2026-11-27 |
| D25 | exp_state 语义 | 运行时未知值返回失败 + reason，同时内部回退 idel + WARN；启动未知值 WARN 后 idel | 调用方看到错误且机械臂不留运动态 | Interview | 2026-11-27 |
| D26 | 出口 gate | `idel` 只认 `kIdle`，运动态只认 `kMotion`，非法组合清三件套并 WARN | 防止任何旧通道残留输出 | Interview | 2026-11-27 |
| D27 | 规格同步 | 先回填 grilling 决策再改代码 | 避免实现与规格漂移 | Interview | 2026-11-27 |
| D28 | 真值话题 | `/base_ff_tip_state`、`/base_ff_elastic_joints` 保留 | 非 FSM 接口，base_comp 验收仍依赖 | Interview | 2026-11-27 |
| D29 | 验收深度 | 实际执行构建、命名扫描、无源回归和 headless A/B | 全量交付，失败则明确报告阻塞 | Interview | 2026-11-27 |
| D30 | 活跃文档 | 同步 execute/11、execute/12、spec-base-motion-feedforward；ADR/bug/legacy 保留 | 活跃语义一致，历史证据不改写 | Interview | 2026-11-27 |
| D31 | 样本参数 | 沿用 `base_motion_topic`、`base_state_timeout`、`inertial_hold_max_extrapolation` | 避免扩大配置面 | Interview | 2026-11-27 |
| D32 | 命名扫描 | 精确匹配旧 hold 参数/状态/话题/消息类型，豁免 `base_ff_motion_*` 与真值话题 | 避免误伤运动态前馈和 base_comp | Interview | 2026-11-27 |
| D33 | 实施顺序 | 消息 → 控制器/参数/通道 → FSM → launch/config/scripts → 文档，最后统一构建 | 接受中途不可编译，保证最终一致 | Interview | 2026-11-27 |

## Dependency Graph & Implementation Order

```text
robot_msgs: 删除 BaseFfHoldStatus.msg / 新增 IdelStatus.msg
        │
        ▼
controller: BaseFfChannel kIdle + exp_state 白名单 + 出口 gate + idel slew 豁免
        │
        ▼
arm_fsm: 删除 BaseFfHoldState / 扩展 IDELState / exit 清理 / 安全重启用
        │
        ▼
arm_base_motion: 重命名 config/launch/scripts / 切 exp_state=idel / 改 status import
        │
        ▼
docs: execute/README、11、legacy 归档、spec/ADR 链接更新
        │
        ▼
验收: 构建 + 命名扫描 + 无源等价 + A/B + 失效/清理 + test_torque
```

建议实施顺序：

- [x] 1. 新增 `IdelStatus.msg`、更新 `robot_msgs/CMakeLists.txt`，删除 `BaseFfHoldStatus.msg`。
- [x] 2. 改 `BaseFfChannel` 为 `kNone/kIdle/kMotion`，更新出口 ramp、clamp、饱和计数和 `CartTrajStatus` 注释。
- [x] 3. 给 `exp_state` 增加已注册状态白名单校验；未知值回退 `idel`。
- [x] 4. 扩展 `IDELState`：参数、base sample、RNEA、mask/gain、状态发布、安全重启用、exit 清理。
- [x] 5. 删除 `BaseFfHoldState` 注册、声明、实现和旧诊断发布。
- [x] 6. 把 `idel` 加入 `state_owns_torque_feedforward()`。
- [x] 7. 重命名 config/launch/scripts，同步 CMake install/launch 引用/ros2 run 命令名。
- [x] 8. 更新文档与历史报告归档。
- [x] 9. 执行构建、命名扫描、无源等价、A/B、失效清理和 `test_torque` 回归。
