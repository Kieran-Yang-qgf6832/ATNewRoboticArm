# waypoint_check

## 用途
多路点轨迹验收。

## 命令

```bash
ros2 run tasks waypoint_check --mode joint --expected '[[0,0,0,0,0,0],[0.3,0.2,-0.2,0,0,0]]'
ros2 run tasks waypoint_check --mode cart --tolerance 0.005 --expected '[[0.35,0.0,0.25,0,0,0,1]]'
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `--mode` | joint / cart |
| `--tolerance` | joint 0.01 rad / cart 0.005 m |
| `--timeout` | 180 |
| `--smooth-window` | 0.20 |

## 通过判据

- 退出码 0；路点距离 ≤ tolerance；峰值 ≤ limit×1.10+noise。

## 失败信号

- arm_waypoints_duration≤0；样本 <10。
