# check_grab_4dof

## 用途
四轴抓块落点验收。

## 命令

```bash
ros2 run view check_grab_4dof --ros-args -p expected_xy:=[-0.3,0.01] -p tolerance:=0.05
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `body_name` | red_box |
| `expected_xy` | [-0.3,0.01] |
| `tolerance` | 0.05 m |
| `timeout` | 5.0 s |

## 通过判据

- x/y 误差 ≤ tolerance，退出码 0。

## 失败信号

- 5 s 无数据或找不到 red_box。
