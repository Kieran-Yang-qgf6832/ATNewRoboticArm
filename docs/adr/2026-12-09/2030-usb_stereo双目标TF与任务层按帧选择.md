# ADR-20261209-2030：usb_stereo 双目标 TF 与任务层按帧选择

- 状态：已实施（两路 ROS 验收通过；六轴抓取仍受 joint5 限位/O18 阻塞）
- 日期：2026-12-09 20:30
- 相关：[六轴双目相机侧上方重定位](1930-六轴双目相机侧上方重定位.md)、
  [usb_stereo 命令卡](../../execute/03-视觉链路/usb_stereo.md)

## 背景

usb_stereo 原来用 `target_kind` 二选一，只发一路 `target_face`。4+2 场景里
大地块和天空块同时存在，任务层无法在同一条链路里分别拿到两类目标；切类别
要重启检测器，旧的单目标语义也不足以支撑后续混用。

## 决策

1. **两路固定输出**：`target_face_big`、`target_face_sky`，话题与 TF 子帧同名，
   父帧仍是左目光学帧。旧的 `target_face` 不再由 usb_stereo 发布；red_quad /
   r1_block 的单目标链路保持原样。契约加入 `robot_msgs/contracts.yaml` 与
   `contracts.hpp`。
2. **每类独立选一个**：用块心 `det.position`（base_link），按到左目相机光心的
   3D 距离近→远；距离差 ≤10mm 视为同一层，再按 base_link 的 y 降序（左→右）、
   z 降序（上→下）。距离容差必须存在：同一摞的检测噪声会让下层块 x 小几毫米，
   严格排序会把“上→下”这一级架空。等于同一层/同一列时才用 z 决定。
   不加最小像素阈值，仍只用 pipeline 现有校验结果。
   baseline 4+2 选中 `big_0` 与 `sky_1`。
   （2026-12-10 21:54 起排序改为机械臂坐标先上后下/先左后右，见 ADR 2154；
   本条保留当时决策。）
3. **缺类处理**：某类没选出来时，在该类话题发 `valid=false` 的 TargetFace，
   不更新该类 TF；任务层看 valid/stamp，不把旧 TF 当新目标。
4. **任务层按 frame 取消息**：`task_context` 订阅两路并按 `child_frame_id`
   缓存；`box_move` 用步骤的 `frame` 查对应消息和 TF，未写时沿用
   `box_move.frame`（默认 `target_face`）。现有 6dof `box_move_demo` 仍是
   red_quad 场景，保持 `target_face`；usb_stereo 步骤显式写
   `frame: target_face_big` / `target_face_sky`。
5. **不新增六轴 sky 序列**：joint5 限位 ±0.4 下，sky 顶面 5D 工具轴 IK 在
   24 个接触偏移和多种子下都不收敛；big_0 的 5D IK 也不收敛（位置可达、
   姿态不可达）。本轮只交付双 TF 与任务层选帧能力，抓取序列等工具/腕部方案
   定了再加。

## 备选方案

- **一个话题发两条消息**：不新增话题，但消费者交错收到两类消息，现有
  latest_target_face 只缓存最后一条，容易串类；
- **只发 TF 不发 TargetFace**：丢法线、尺寸、position_source，任务层无法复用；
- **保留 target_kind 切换**：一次只能拿一类，4+2 混用要重启检测器；
- **严格 x 升序、无容差**：实测同一摞会因 5mm 检测噪声选到下层；
- **相机光学系排序**：与画面一致，但用户要求 base_link 世界系。

## 验证

- 60 帧 ROS：`/target_face_big` 面心 5.34mm / 法线 1.98° / 箱心 10.31mm PASS；
  `/target_face_sky` 顶面心 11.73mm / 法线 0° / 箱心 11.73mm PASS。
- `/usb_stereo/detections` 的 `selected` 为 big_0 `[0.7715,-0.2116,0.525]`、
  sky_1 `[0.4291,-0.1683,0.1]`。
- 任务层 smoke：`box_move` 用 `frame: target_face_big` 拿到目标（age 0.152s，
  face `[0.598,-0.191,0.525]`），控制器因目标不可达拒绝（最近可达仍差
  0.0529m / 14.866°），属于已知六轴抓取约束，不是消息/帧选择问题。

## 后果

- usb_stereo 的输出接口从单路变为两路，旧的 `/target_face` 订阅者需改用
  `target_face_big`/`target_face_sky`；
- 任务层多两路订阅，内存与回调开销可忽略；`box_move` 的 frame 必须与话题/
  子帧一致，写错会在 target_timeout 内报“no valid target in frame ...”；
- 六轴 big/sky 抓取仍不可执行；本 ADR 不改变 joint5 限位或工具轴方案。

## 后续探索（侧抓，未采纳）

为验证“放宽限位能否侧抓”，增加了仅仿真用的
`robotic_arm_sim_wide.urdf/xml`、`scene_vision_stereo_wide.xml`，并给
`arm_controller_test_sim.launch.py` 加了 `urdf_path` 覆盖（默认空，不影响
常规仿真/实机 profile）。在这些文件上搜索了 180 个侧抓 IK、253 个侧面接触
偏移和 362 个顶面偏移，最终位姿仍与 `sky_0`/`big_2`/`big_3` 等周围块碰撞；
joint_move 残差 0.52 rad。4+2 布局对当前臂/工具过密，**无碰撞位姿不存在**。
因此没有建单块场景，也没有改默认 URDF/MJCF 限位；宽限位文件仅作为后续
实验材料保留。
