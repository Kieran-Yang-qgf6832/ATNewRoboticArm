# plot_rosbag

## 用途
rosbag 出图。

## 命令

```bash
ros2 run launch_pack plot_rosbag
ros2 run launch_pack plot_rosbag .ros/ros2bags/arm_sim_20261114-143345 --out-dir /tmp/plots --dpi 180 --no-html
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `bag` | bag 目录 |
| `--out-dir` | docs/rosbags/<bag> |
| `--dpi` | 140 |
| `--no-html` | 只出 PNG |

## 通过判据

- 每关节 PNG/HTML；打印消息数统计。

## 失败信号

- 无 metadata.yaml；缺命令话题降级只画反馈。
