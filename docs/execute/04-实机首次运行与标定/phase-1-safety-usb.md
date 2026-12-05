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
| `update_rate` | 100 |

## 通过判据

- 设备枚举为 0483:5741；CDC 能打开。

## 失败信号

- 模板 PID 0x5740；状态帧拆包导致 100 ms 超时。
