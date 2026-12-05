# check_sim_vision

## 用途
视觉数值验收，退出码 0=PASS。

## 命令

```bash
ros2 run view check_sim_vision
ros2 run view check_sim_vision --ros-args -p target_kind:=top_face -p box_center:=[-0.5,0.0,0.1] -p box_size:=0.2 -p box_yaw_deg:=45.0
# 单面红箱 / 单面天块
ros2 run view check_sim_vision --ros-args -p target_kind:=top_face -p box_center:=[-0.5,0.0,0.175] -p box_size:=0.35
ros2 run view check_sim_vision --ros-args -p target_kind:=top_face -p box_center:=[-0.5,0.0,0.1] -p box_size:=0.2
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `samples` | 30 |
| `timeout` | 20.0 |
| `box_center` | [0.8,0,0.175] |
| `box_size` | 0.35 |
| `target_kind` | face / top_face |
| `tolerance_face_center_m` | 0.020 |
| `tolerance_normal_deg` | 3.0 |

## 通过判据

- 面心 ≤20 mm、法线 ≤3°、箱心 ≤15 mm、边长 ≤15 mm。
- `top_face` 接受 single/dual/triple，但 `position_source` 必须是 `POS_BOX_TOP`。
- 单面场景的预期结果是 `mode=single`；脚本强制的是 `has_box=true` 与 `source=box_top`。

## 失败信号

- `face` 模式出现 mode=single；`top_face` 的 source 不是 box_top；has_box=false。
