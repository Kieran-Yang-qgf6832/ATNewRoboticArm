# phase-4-joint-calibration

## 用途
标定关节方向与零位。

## 命令

```bash
./build/arm_controller/joint_calibrate --ros-args -p joint:=1 -p step:=0.05
./build/arm_controller/joint_calibrate --ros-args -p print_zero:=true
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `joint` | 关节号 |
| `step` | 0.05 rad |
| `duration` | 2.0 s |
| `dwell` | 1.0 |
| `steps` | 1 |

## 通过判据

- 打印 zero_new = zero_old + dir × q_urdf；退出切回 idel。

## 失败信号

- 无 /joint_states；dir 非 ±1；标定文件缺项。
