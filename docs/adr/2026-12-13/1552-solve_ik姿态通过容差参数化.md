# SolveIK 姿态通过容差参数化（六轴 30°）

- 日期：2026-12-13 15:52
- 状态：已实施
- 相关：[ADR 2026-12-12/1916 box_move 前自动 pregrasp](../2026-12-12/1916-box_move自动pregrasp.md)、
  [O45 box_pregrasp 十厘米外侧点超出实机 joint5 限位](../../bugs/2026-12-12/2010-box_pregrasp十厘米外侧点超出实机joint5限位.md)、
  [box_pregrasp 步骤](../../execute/05-任务层与序列/steps/box_pregrasp.md)

## 背景

SolveIK 服务（`/arm_controller/solve_ik`，当前唯一调用方是 `box_pregrasp`）此前把
工具轴容差写死在 `solve_ik_service.cpp`：收敛 1.0°、通过 5.0°。O45 记录远端箱位
（x≈1.0）的 10 cm pregrasp 点位置可达，但工具轴只能对齐到约 15°，按 5° 通过判据必然
失败；每调整一次容差都要改代码重编译。六轴 profile 对 pos_move 已有按臂型配置容差的
先例（`pos_move_axis_tolerance_deg`），SolveIK 却仍是硬编码。

## 决策

1. SolveIK 服务的两档工具轴容差改为控制器参数：
   - `solve_ik_axis_tolerance_deg`：通过判据，代码默认 5.0°；
   - `solve_ik_axis_converge_tolerance_deg`：迭代停止判据，代码默认 1.0°。
   两者必须 `auto_declare`（C6），改 YAML 后重启控制器生效。
2. 六轴 `config/arms/6dof.yaml` 只把通过档覆盖为 30.0°，收敛档保持 1.0°；
   四轴与其他臂型不覆盖，行为保持 5°/1°。
3. 语义与 pos_move 两档一致：能对齐的目标仍按 1° 精确对齐并停；只有确实对不齐时，
   最终轴误差 ≤30° 才判通过。
4. 靠通过档放行时，SolveIK 服务打 WARN，包含实际 `axis_error`、收敛档与通过档；
   不扩展 `SolveIK.srv` 协议。
5. 下游 `box_move` 的任务层工具轴验收保持 `position_move.axis_tolerance_deg: 5.0°`；
   box_pregrasp 只负责粗定位，最终对齐仍由 box_move 负责，修不回来时按失败暴露。

## 验收

- `./build.sh --packages-select arm_controller` 通过。
- 仿真控制器启动日志显示 `SolveIK service ... axis_converge=1 deg, axis_pass=30 deg`。
- 服务直调边界案例（同一目标：位置为零位末端位置，姿态绕 z 轴偏 150°，工具轴差 8.95°）：
  - 5° 配置：`success=False, error_code=1 (UNREACHABLE), axis_error=0.156182 rad`；
  - 30° 配置：`success=True, axis_error=0.156182 rad (8.949°)`，并打印
    `SolveIK accepted with relaxed tool-axis tolerance: axis_error=8.949 deg exceeds converge 1 deg (pass 30 deg)`。
- `handover_pregrasp_sim` 回归：`box_pregrasp` IK `axis_error=0.000015 rad`（精确对齐、
  无 relaxed WARN），`box_pregrasp` / `box_move` 序列 `finished`；`box_move` 位置误差
  0.0128 m、工具轴误差 2.72°（< 5° 验收）。

## 后果

- SolveIK 只被 box_pregrasp 使用，参数化不影响其他控制路径。
- 30° 通过不代表抓取姿态可用：吸盘在 15°–30° 偏差下是否贴得住需实机验证；
  本次只解决 IK 放行问题，不改变 O45 的实机可达性结论。