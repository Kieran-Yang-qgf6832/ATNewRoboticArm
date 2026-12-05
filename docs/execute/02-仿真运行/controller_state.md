# controller_state

## 用途
查询/切换控制器状态。

## 命令

```bash
ros2 topic echo --once /arm_controller/state
ros2 param get /arm_controller current_state
ros2 param set /arm_controller exp_state reset
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `exp_state` | 期望状态 |
| `current_state` | 实际状态，500 ms 刷新 |

## 通过判据

- 约 0.5 s 后 current_state 与期望一致。

## 失败信号

- 未知 exp_state 回落 idel；立刻读 current_state 可能是旧值。
