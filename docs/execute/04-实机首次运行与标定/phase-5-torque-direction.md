# phase-5-torque-direction

## 用途
核对力矩方向与重力前馈符号。

## 命令

```bash
ros2 param set /arm_controller test_torque_joint 2
ros2 param set /arm_controller test_torque_value 2.0
ros2 param set /arm_controller test_torque_duration 0.2
ros2 topic echo /joint_states
ros2 param set /arm_controller test_torque_joint 0
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `test_torque_joint` | 0..N |
| `test_torque_value` | ≤5 N·m |
| `test_torque_duration` | ≤0.5 s |
| `gravity_compensation_scale` | 0.5 → 1.0 |

## 通过判据

- +2 N·m/200 ms 时 q 增大；scale=1.0 起步 Δτ ≤1 N·m。

## 失败信号

- 用过冲判方向；scale=0.5 只降静差。
