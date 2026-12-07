# joint_console 输入单位统一为弧度

日期：2026-12-06 17:02
类型：接口变更 / 配置变更 / 文档

## 变化

- `joint_console` 终端与 Qt UI 的目标关节角统一为**弧度**：
  - 终端提示、目标回显、限位表、单步上限只显示 rad，删除度换算与 `format_deg`；
  - Qt 窗口列头改为 `Current/Target/Limits (rad)`，后缀 ` rad`，目标与当前值显示
    4 位小数，步进 0.01 rad；未配置限位时范围 ±2π。
- `joint_limits` 配置键 `max_step_deg` → `max_step_rad`，每关节 `min`/`max` 直接写弧度；
  解析器遇到旧键会报错退出，不做兼容。
- `tasks.yaml` 与 `tasks_4dof.yaml` 同步改为弧度。六轴门禁保持原有收紧值换算
  （±1.7995 / ±1.5708 / ±2.9007 / -2.0002..1.7995 / ±0.61087 / ±3.14159），
  不是 URDF 原值；四轴值与 4dof URDF 一致。

## 接口

- `joint_console_only` 与 `joint_console_ui` 的输入、回显、限位全部按 rad。
- 旧任务配置中的 `joint_limits.max_step_deg` 不再被接受，启动时直接报错。
- 笛卡尔姿态阈值 `max_drift_deg`、`axis_tolerance_deg` 与控制器
  `pos_move_axis_tolerance_deg` 保持度，不在本次范围内。

## 验证

- `colcon build --packages-select tasks` 通过。
- 六轴仿真 `arm_controller_test_sim.launch.py`（headless）跑 `joint_console_only`：
  管道输入 `0.2 / 0.1 / -0.1 / 0 / 0.1 / 0` rad、执行 2.0 s，轨迹正常下发，
  最大关节残差 0.0128 rad（仅告警）；输入 `10.0` rad 被限位
  `[-1.7995, 1.7995] rad` 拦下并要求重输。
- Qt `joint_console_ui`：窗口显示 `Current/Target/Limits (rad)`、4 位小数与 rad 后缀；
  `Use current → Execute` 下发后到位最大误差 0.0000 rad；Exit 后控制器回到 idel。
- UI 冒烟中观察到：控制器回 idel 后 `task_runner` 未在约 1 min 内自行退出，需手动终止。
  该现象与单位改动无关，待单独排查。

## 已知影响

- 习惯按度输入的用户：`10` 会被限位拦下，`0.5` 会被当作 0.5 rad（约 28.6°），
  需要按弧度重新习惯。
- 旧配置 `max_step_deg` 不兼容，升级时必须同步两份 tasks yaml。
