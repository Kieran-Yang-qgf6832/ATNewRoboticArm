# box_pregrasp

## 用途

在 `box_move` 前自动计算并到达预抓取点：读取视觉目标面，沿箱外法线退 10 cm 得到首选点，
调控制器 `SolveIK` 解成关节角，再用关节空间两点轨迹移动到该点。替代 `tasks.yaml`
`points` 里手工离线算好的静态 pregrasp 关节点。

## YAML 字段

| 字段 | 类型 | 必填 | 默认 | 说明 |
| --- | --- | --- | --- | --- |
| `type` | string | 是 | 无 | 固定 `box_pregrasp` |
| `duration` | number > 0 | 否 | 4.0 s | 关节空间运动时长 |
| `tolerance` | number > 0 | 否 | 0.02 rad | 关节到位残差告警阈值；覆盖交接区约 0.019 rad 的已知静态关节误差 |
| `frame` | string | 否 | `box_move.frame` | 视觉目标帧，须与 `TargetFace.child_frame_id` 一致；`auto` 表示读取共享黑板 `handover.target_frame` |
| `tool_offset` | number ≥ 0 | 否 | `box_move.tool_offset` | link6 原点到工具尖端沿工具轴的距离 |
| `offset` | number[3] | 否 | 空 | 基座系附加位移，与 box_move 同义 |
| `pregrasp_distance` | number ≥ 0 | 否 | `pregrasp.distance` | 覆盖首选点沿箱外法线的退出距离 |
| `pregrasp_search_radius` | number ≥ 0 | 否 | `pregrasp.search_radius` | 覆盖球面搜索半径 |
| `pregrasp_search_step` | number > 0 | 否 | `pregrasp.search_step` | 覆盖搜索步长 |

`offset` / `tool_offset` / `frame` 与 box_move 完全一致；两步写相同参数才能得到同一目标。

## 行为

1. 等待一帧 `valid=true`、时间戳在 `box_move.max_age` 内，且 stamp **不早于本次
   acquire 开始**的目标面；
2. link6 目标 = 面心 + `tool_offset` × 箱外法线 + `offset`；
3. 首选 pregrasp = link6 目标沿箱外法线再退 `pregrasp.distance`（默认 10 cm）；
   姿态沿 box_move 语义：工具轴对准目标面 +Z，绕工具轴滚转由 5D IK 种子决定；
4. 首选点不可解时以它为球心搜索：先试当前位置方向，再试箱外半球
   `direction_count` 个均匀方向；每方向按 `search_step` 由近到远，最多到 `search_radius`；
5. 命中后把 snapshost 写入共享目标存储，执行 `joint_move`（当前实测角 → IK 解）。

搜索失败、IK 服务不可用或关节运动失败时步骤失败，由 TaskExecutor 回退 idel；
不会自动改用静态关节点。

## IK 服务

- 服务：`/arm_controller/solve_ik`（`robot_msgs/srv/SolveIK`）；
- 模式：5D `position_tool_axis`；种子为当前实测关节角；
- 工具轴两档容差：`solve_ik_axis_converge_tolerance_deg`（默认 1°）决定迭代停止，
  `solve_ik_axis_tolerance_deg`（默认 5°，六轴 profile 为 30°）决定最终是否放行；
  靠通过档放行时控制器打 WARN，日志含实际 `axis_error`；
- 单次超时 `pregrasp.request_timeout_s`（默认 1 s），服务等待
  `pregrasp.service_wait_s`（默认 5 s），总搜索预算 `pregrasp.search_budget_s`（默认 15 s）；
- 控制器侧使用独立求解器实例，不进入 500 Hz 实时回路。

## 与 box_move 的衔接

`box_move` 优先复用这里写入的目标快照；运动超过 `box_move.max_age` 后会重新读取最新目标，
并与快照比较面心位置：漂移 ≤ `pregrasp.snapshot_drift_tolerance`（默认 1 cm）才继续，
超过则失败。

## 验收与排错

正常日志：

```text
box_pregrasp: frame 'target_face_big', target age ..., box goal [...], normal [...], distance 0.100 m ...
box_pregrasp: selected preferred (+0.000 m), target [...], 1 IK attempt(s); moving in 4.00 s
box_pregrasp: reached pregrasp, ready for box_move
```

常见失败：

- `no valid target ...`：视觉未检出目标或帧名/`use_sim_time` 不一致；
- `SolveIK service ... not available`：控制器未加载或服务名不是 `/arm_controller/solve_ik`；
- `pregrasp search exhausted ...`：91 个候选点均不可解，需要检查目标可达性/臂型限位；
- `target moved ... since box_pregrasp`：pregrasp 运动期间目标漂移超过 1 cm。

## 示例

```yaml
- {type: box_pregrasp, frame: target_face_big, duration: 4.0}
- {type: box_move, frame: target_face_big, duration: 2.0}
```

旧静态关节点的 pregrasp 仍保留在 `points` 中供既有演示使用，但换模型/布局后不保证有效
（O18）；新任务默认走自动 `box_pregrasp`。
> **实机限制**：near-side frontal 目标的 10 cm 外侧点需要 joint5 ≈ 0.997 rad，
> 实机/标准模型 joint5 ±0.4、wide ±0.8 均不可达。当前自动 pregrasp 验收
> 使用仿真专用 ±1.2 模型（`robotic_arm_sim_pregrasp.urdf`），生产/实机 profile 未改动；
> 见 [O45](../../../bugs/2026-12-12/2010-box_pregrasp十厘米外侧点超出实机joint5限位.md)。