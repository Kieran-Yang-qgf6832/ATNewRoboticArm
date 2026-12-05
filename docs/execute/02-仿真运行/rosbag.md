# rosbag

## 用途
录制关节命令/状态/控制器状态。

## 命令

```bash
ros2 launch launch_pack arm_bag_record.launch.py bag_dir:=/data/bags bag_name:=mytest
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `record_bag` | true |
| `bag_dir` | 空=项目根/.ros/ros2bags |
| `bag_name` | arm |
| `bag_storage` | mcap |

## 通过判据

- 输出 <bag_dir>/<name>_<时间戳>/ 且含 metadata.yaml。

## 失败信号

- kill -9 写不出 metadata；话题暂时不存在不报错。
