# box_move 前自动 pregrasp

- 日期：2026-12-12 20:30
- 状态：已完成（仿真验收通过；实机 10 cm 可行性见 O45）
- 相关：[ADR 2026-12-12/1916](../../adr/2026-12-12/1916-box_move自动pregrasp.md)、
  [O45 十厘米外侧点超出实机 joint5 行程](../../bugs/2026-12-12/2010-box_pregrasp十厘米外侧点超出实机joint5限位.md)

## 变更

新增 `box_move` 前的自动预抓取链路：

- `robot_msgs/srv/SolveIK.srv`：6 维位姿 + `position_tool_axis` / `full_6dof` 模式 +
  当前关节角种子；返回关节解、错误码与诊断；
- 控制器新增 `/arm_controller/solve_ik` 服务：使用独立
  `ModelFromURDF + TaskMapping + ArmSolve` 实例，不进入 500 Hz 实时回路；
- 任务层新增 `box_pregrasp` 步骤：
  - 共享 `BoxTargetStore` 目标快照，`box_move` 过期重读并检查 1 cm 漂移；
  - 首选点 = box_move link6 目标沿箱外法线退 10 cm；
  - 失败时以首选点为球心，当前位置方向优先 + 箱外半球 8 方向搜索；
  - 命中后走单段关节空间 `joint_move`；
- `tasks.yaml` 新增 `pregrasp` 段；步骤默认 `executor/steps/box_pregrasp/box_pregrasp.yaml`；
- 新增 `handover_box_pregrasp` 序列与 `handover_pregrasp_sim.launch.py`
  一条龙仿真入口（joint5 ±1.2，仅仿真验收）；
- 旧静态 pregrasp 关节点保留为 legacy，现有序列不变。

同时修复 `BoxTargetResolver` 忽略步骤 `frame` 的问题：`target_face_big` 不再被全局
`target_face` 覆盖。

## 验证

- `./build.sh --packages-select robot_msgs arm_controller tasks arm_model launch_pack` 通过；
- 任务层单测 43 项全部通过（新增 box_target 5、pregrasp_planner 5、handler
  validation 10、handler run 11 等）；
- `handover_box_pregrasp` 在 `handover_pregrasp_sim.launch.py` 六轴 wide 双目场景端到端：
  - 视觉目标 `valid=true`；
  - IK 命中首选点，残差 `0.000347 m`，1 次尝试；
  - pregrasp 关节残差 `0.0186 rad`（容差 0.02）；
  - box_move 位置误差 `0.0107 m`、工具轴误差 `2.38°`；
  - 序列 `finished`，task_runner 正常退出。
- `python3 docs/tools/check_docs.py` 通过。

## 兼容性与限制

- 现有 `tasks.yaml` 序列、话题/参数接口、静态关节点不变；
- `box_pregrasp` 对不可达目标保持失败并回退 idel，不静默使用静态点；
- near-side frontal 目标的 10 cm 外侧点需要 joint5 ≈ 0.997 rad，实机/标准
  （±0.4）与 wide（±0.8）都不可达；仿真验收使用 joint5 ±1.2 的独立模型，
  生产/实机 profile 未修改。见 O45。