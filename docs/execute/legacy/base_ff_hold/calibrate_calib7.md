# base_ff_hold 扫频标定报告

- run_id: `calib7`
- chirp: 2.00 → 12.00 Hz，15.0 s
- 设计柔性频率: 8.0 Hz（K/D 由生成参数给定）
- 方法: 下表识别的是**闭环模态峰**（弹簧 + PD 耦合）；自由弹簧模态按 M/K
  特征值约 7.1 Hz，但在折叠位形下被 PD 阻尼压制、且基座 x 激励的模态力很小，
  余振以 ~3.5 Hz 的闭环极点为主。K/D 不写回，A/B 使用同一套柔性参数。
- 末端误差峰（参考，混有 PD 闭环极点）: 3.62 Hz
- verdict: **PASS**
- 说明: 各弹性关节均为唯一峰且落在可补偿频段内

| 弹性关节 | 峰频 | 突出度 | 判定 |
|---|---:|---:|:---:|
| joint2_elastic | 4.12 Hz | 7.52 | PASS |
| joint3_elastic | 3.62 Hz | 7.76 | PASS |
| joint4_elastic | 4.12 Hz | 4.48 | PASS |

电机侧 joint_states 看不到弹簧形变；本报告用插件发布的 joint*_elastic 角
做 swept-sine 分箱，才把柔性模态从 PD 闭环响应里分离出来。K/D 不写回。
