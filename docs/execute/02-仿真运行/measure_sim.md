# measure_sim

## 用途
参数辨识激励与测量，输出 CSV。

## 命令

```bash
ros2 launch launch_pack arm_measure_sim.launch.py
ros2 launch launch_pack arm_measure_sim.launch.py run_measure:=false
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `csv_file_path` | measured_for_identification.csv |
| `run_measure` | true |
| `trajectory_period` | 10.0 |
| `trajectory_repeat_cnt` | 1 |
| `step_timeout` | 240.0 |
| `trajectory_seed` | 0 |

## 通过判据

- 输出 CSV；idel → measure → idel 后退出。

## 失败信号

- step_timeout=30；覆盖项塞进 /** 静默失效；实机不支持 measure。
