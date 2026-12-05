# 04 实机首次运行与标定

> 运行指南：按顺序执行以下命令卡；设计原因见 ADR。

## Phase 顺序

1. [phase-1-safety-usb.md](phase-1-safety-usb.md)
2. [phase-2-loopback.md](phase-2-loopback.md)
3. [phase-3-real-compat.md](phase-3-real-compat.md)
4. [phase-4-joint-calibration.md](phase-4-joint-calibration.md)
5. [phase-5-torque-direction.md](phase-5-torque-direction.md)
6. [phase-6-disconnect-check.md](phase-6-disconnect-check.md)

## 任务层

`arm_real.launch.py` 不启动任务层。手动启动 `task_runner` 的完整命令（六轴/四轴、
纯运动与视觉前置）见 [manual_run](../05-任务层与序列/manual_run.md)。
