# box_move 前自动 pregrasp（SolveIK + 关节空间）

- 状态：已实施（仿真验收通过；实机 10 cm 不可行见 O45）
- 日期：2026-12-12 19:16
- 相关：[ADR 2026-12-11/2035 box_move 短弧与 minus_z](../2026-12-11/2035-六轴工具轴改minus_z与box_move短弧路径.md)、
  [O18 模型更新后目标点未重测](../../bugs/2026-11-14/1730-模型更新后目标点未重测.md)、
  [O44 cart_traj 预检超时](../../bugs/2026-12-11/2146-cart_traj预检超时导致轨迹时钟跳过起点.md)

## 背景

现有 box_move 前的 pregrasp 全部是**离线算好的静态关节点**（`points.box_pregrasp`、
`box_low_pregrasp`、`handover_minus_z_pregrasp`）：换模型、布局、箱体或相机后必须人工重算，
否则目标不可达（O18）；从 ready 直接走约 1 m 到目标时，端点可达不等于路径可达（INV10），
容易进入不利腕部分支并触发 O44。

任务层目前没有任何逆解通道：控制器不暴露 IK 服务，`robot_msgs` 无 srv，`ik_solve` 只是
未安装的离线工具。因此「自动 pregrasp」的真正缺口是运行时 IK，而不是步骤框架。

## 决策

### 几何

1. box_move 目标沿用现有语义：link6 目标位置 = 面心 + `tool_offset` × 箱外法线
   （`normal_base = -face_z`）+ `offset`。
2. 首选 pregrasp = 该目标沿箱外法线再退 **10 cm**；不沿目标四元数的局部 -Z（6dof
   minus_z 下该方向指向箱内）。
3. pregrasp 姿态沿用 box_move 的目标姿态语义：工具轴对准目标面 +Z（箱内），
   绕工具轴滚转按当前实测姿态做最小旋转，即 5D 约束。
4. `box_pregrasp` 的几何字段与 box_move 完全对齐：`frame` / `tool_offset` / `offset` /
   `duration` / `tolerance`；两步写相同参数才能得到严格一致的目标。

### 搜索

5. 「合适」= SolveIK 成功且解在关节限位内；不做在线碰撞检测，碰撞风险用 wide 仿真验收。
6. 首选点不可解时做球面搜索：球心为首选点，半径 10 cm；方向集为「当前位置方向优先 +
   箱外半球 8 个均匀方向（上下左右及 4 斜向，以目标面切平面为基）」；每个方向从
   1 cm 到 10 cm 由近到远，命中即停；最多 1+9×10 = 91 次 IK。
7. 全部候选失败则步骤失败并由 TaskExecutor 统一回退 idel；**不**自动改用旧静态关节点。

### IK 通道

8. 控制器新增 `SolveIK` 服务（`robot_msgs/srv/SolveIK.srv`），复用控制器自己的模型、
   URDF、tool_axis、mapping 与限位；任务层只做服务客户端，不引入 Pinocchio/Eigen。
9. 请求：6 维位姿 `[x, y, z, rx, ry, rz]`（base 系）+ 模式枚举
   （`position_tool_axis` / `full_6dof`）+ 当前实测关节角种子；响应：成功标志、
   关节解、失败原因。
10. 本次使用 5D `position_tool_axis`；每次搜索都用**当前实测关节角**作种子，
    保证解靠近当前分支且与最终 joint_move 起点一致。
11. 预算：单次服务超时 1 s、总搜索预算 15 s、服务可用等待 5 s；超预算立即失败并
    报告已尝试次数。

### 任务形态

12. 新增独立步骤 `box_pregrasp`，显式写在 box_move 之前；不改 box_move 的
    验收语义，也不在 box_move 内隐藏自动逻辑。
13. `box_pregrasp` 读取一帧有效目标并写入共享目标快照；box_move 在 `max_age` 内复用。
    快照过期时 box_move 重新读取最新目标，并与快照比较：位置差 ≤ 1 cm 才继续，
    超过则失败。
14. duration 可选，默认 4.0 s；运动为单段两点 joint_move（当前实测角 → IK 解），
    复用现有 `JointMotion`。
15. 现有静态关节点保留并标记 legacy；新序列只用自动 `box_pregrasp`，文档说明静态点
    换模型/布局后不再保证有效。

### 范围与验收

16. 六轴 wide 仿真验收；四轴保持接口兼容（SolveIK 按控制器当前 mapping 工作），
    本次不纳入四轴验收。
17. O44（cart_traj 轨迹时钟跳过起点）不纳入本次，控制器实时路径单独修；验收序列
    不依赖该修复。
18. 新增 `handover_box_pregrasp` 序列：reset → joint_move ready → wait →
    box_pregrasp(target_face_big) → box_move(target_face_big) → idel。
19. 验收判据 = 序列退出码 0 + 日志分阶段判据：快照、首选点/最终选择点与回退方向、
    SolveIK 成功、pregrasp 关节到位残差 ≤ tolerance、box_move 位置/工具轴达标，
    且无预检拒绝或力矩跳变。
20. 分四阶段交付，每阶段停下验收：
    ① SolveIK 协议与控制器服务 → ② 目标快照/几何搜索组件 →
    ③ box_pregrasp handler、序列与文档 → ④ fake IK 单测 + wide 端到端验证。

## 后果

- 跨 `robot_msgs`、`arm_controller`、`tasks` 三个包；控制器服务需独立于 500 Hz 实时
  回路，避免与 FSM 共用未加锁的求解器状态。
- 91 次 IK 的搜索上限在慢控制器上可能触发 15 s 总预算，日志必须记录尝试次数与
  中途失败原因。
- 任务层新增 `box_pregrasp` 步骤与快照组件；`box_move` 需要读取快照并处理过期重读。
- 旧静态点与新自动步骤并存，文档必须明确「静态点 legacy / 自动步骤默认」。
- 新服务为后续 6D IK、其他接近动作留下通用入口。

## 验证

```bash
./build.sh --packages-select robot_msgs arm_controller tasks arm_model launch_pack
./build/tasks/test_box_target
./build/tasks/test_pregrasp_planner
./build/tasks/test_handler_validation
./build/tasks/test_handler_run
ros2 launch launch_pack handover_pregrasp_sim.launch.py
```

实施结果：

- 任务层单测 43 项全部通过；
- `handover_box_pregrasp` 在六轴 wide 双目场景端到端通过：
  `target_face_big` 有效，IK 命中首选点（残差 0.000347 m），pregrasp 关节残差
  0.0186 rad（容差 0.02），box_move 位置误差 0.0107 m、工具轴误差 2.38°，
  序列 `finished`，task_runner 正常退出；
- 发现并修复共享目标解析器忽略步骤 `frame` 的问题；
- 实机限制：near-side frontal 的 10 cm 外侧点需要 joint5 ≈ 0.997 rad，
  实机/标准 ±0.4 与 wide ±0.8 均不可达。验收使用仿真专用 joint5 ±1.2 模型
  `handover_pregrasp_sim.launch.py`，生产 profile 未改动；见
  [O45](../../bugs/2026-12-12/2010-box_pregrasp十厘米外侧点超出实机joint5限位.md)。