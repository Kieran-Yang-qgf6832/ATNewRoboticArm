# phase-2-loopback

## 用途
不接 USB 的控制器启动冒烟。

## 命令

```bash
ros2 launch launch_pack arm_real.launch.py loopback:=true
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `loopback` | true |
| `show_rviz` | false |
| `record_bag` | true |
| `service_call_timeout` | 30 |

## 通过判据

- 标定文件解析；task_dim=5；real_mode=true；控制器激活。

## 失败信号

- 接真机忘关 loopback；标定文件非法。
