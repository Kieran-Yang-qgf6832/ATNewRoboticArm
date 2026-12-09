# phase-1-safety-usb

## 用途
确认急停与 USB 设备枚举。

## 命令

```bash
lsusb -d 0483:5741
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `VID/PID` | 0483:5741 |
| `state_timeout_ms` | 100 |
| `startup_state_timeout_ms` | 1000 |
| `update_rate` | 100 |

## 启动初始位置

硬件激活时只接受**激活时刻之后到达**的首帧 MCU 状态（窗口
`startup_state_timeout_ms`）：

- 首帧按 `q_urdf = dir * (q_raw - zero)` 写入状态，并用同一姿态初始化命令，
  控制器激活后的 `idel` 锁存的即为实测角；
- 日志按关节打印 `初始位置 jointX: ... rad`，应与现场姿态一致；
- 窗口内没有首帧则拒绝激活；`calibration.zero` 与 URDF 零位不受影响。

## 通过判据

- 设备枚举为 0483:5741；CDC 能打开。
- 硬件激活到控制器激活期间机械臂不向 URDF 零位运动，日志初始角与现场一致。

## 失败信号

- 模板 PID 0x5740；状态帧拆包导致 100 ms 超时。
