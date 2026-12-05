# simulation

## 用途
只起 MuJoCo 仿真与控制器，不起任务层/视觉。

## 命令

```bash
ros2 launch launch_pack arm_controller_test_sim.launch.py
```

## 参数

| 参数 | 常用值 |
| --- | --- |
| `arm_type` | 6dof / 4dof |
| `mujoco_model` | 场景 MJCF |
| `controller_overlay` | 控制器覆盖 YAML |
| `headless` | false |
| `show_rviz` | true |
| `record_bag` | true |

## 通过判据

- 控制器成组激活；bag 写到 .ros/ros2bags/arm_sim_<时间戳>。

## 失败信号

- 双 /clock、双 /joint_states；同域另一个 robot_state_publisher。
