# phase-6-disconnect-check

## 用途
验证断链后上位机停止下发。

## 命令

```bash
ros2 launch launch_pack arm_real.launch.py record_bag:=true
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `state_timeout_ms` | 100 |
| `CDC 发送超时` | 2 ms |
| `控制周期` | 100 Hz |

## 通过判据

- 日志出现通信中断；控制器停止下发新目标。

## 失败信号

- 固件无看门狗，会继续执行最后一帧；靠物理急停。
