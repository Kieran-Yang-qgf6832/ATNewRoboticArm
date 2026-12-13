# SolveIK 姿态通过容差参数化（六轴 30°）

- 日期：2026-12-13 15:52
- 类型：新功能 / 配置变更 / 接口参数 / 验证
- 相关：[ADR-20261213-1552](../../adr/2026-12-13/1552-solve_ik姿态通过容差参数化.md)、
  [box_pregrasp 步骤](../../execute/05-任务层与序列/steps/box_pregrasp.md)

## 变更

- `SolveIkService` 新增 `solve_ik_axis_tolerance_deg`（默认 5°）与
  `solve_ik_axis_converge_tolerance_deg`（默认 1°）两个控制器参数，替代硬编码常量。
- 六轴 `config/arms/6dof.yaml` 将 `solve_ik_axis_tolerance_deg` 覆盖为 30°；
  四轴与其他臂型保持默认。
- 靠通过档放行时打印 WARN（含实际 `axis_error`），避免与 1° 精确对齐混淆。
- `box_move` 的任务层 `axis_tolerance_deg` 保持 5° 不变。

## 兼容性

- `SolveIK.srv` 协议不变，服务调用方式不变。
- 六轴 box_pregrasp 的 IK 通过能力放宽到 30°，仅影响 box_pregrasp；正常目标仍按
  1° 收敛。
- 30° 只解决 IK 放行，不代表实机吸盘抓取姿态可用（见 O45）。

## 验证

- `./build.sh --packages-select arm_controller` 通过。
- 服务直调边界案例：同一目标 5° 配置返回 `UNREACHABLE`，30° 配置放行并打印
  relaxed WARN（`axis_error=8.949 deg`）。
- `handover_pregrasp_sim` 回归：`box_pregrasp` IK 轴误差 `0.000015 rad`、无 WARN，
  `box_move` 工具轴误差 2.72° < 5°，序列 `finished`。细节见 ADR。