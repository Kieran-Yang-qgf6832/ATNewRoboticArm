# usb_stereo 双目标 TF 与任务层按帧选择

日期：2026-12-09 20:30
类型：接口变更 / 行为变化 / 验证

## 变化

- usb_stereo 同时发布 `target_face_big`、`target_face_sky` 两路 TargetFace 与
  同名 TF；旧 `target_face` 不再由它发布，`target_kind` 参数删除。
- 每类独立选择：块心到左目相机光心距离近→远（10mm 容差），再按 base_link
  y 降序（左→右）、z 降序（上→下）；baseline 4+2 选 big_0 与 sky_1。
  （2026-12-10 21:54 起已改为机械臂坐标优先，见 changelog 2154。）
- 某类缺失时发 `valid=false`，不更新该类 TF。
- 任务层订阅两路并按 `child_frame_id` 缓存，`box_move` 用步骤 `frame` 取消息；
  现有 red_quad 的 `box_move_demo` 保持 `target_face`，usb_stereo 步骤显式写
  `target_face_big` / `target_face_sky`。
- 契约新增 `target_face_big` / `target_face_sky`；view_sim 去掉 usb_stereo 的
  `target_kind` 映射。

## 验证

- `/target_face_big` 60 帧：面心 5.34mm / 法线 1.98° / 箱心 10.31mm PASS。
- `/target_face_sky` 60 帧：顶面心 11.73mm / 法线 0° / 箱心 11.73mm PASS。
- 任务层 smoke：box_move 找到 `target_face_big` 目标；控制器预检因目标不可达
  拒绝（最近可达差 0.0529m / 14.866°），是已知六轴 joint5/tool-axis 约束。

## 已知影响

- 旧的 `/target_face` usb_stereo 订阅者必须迁移到两路新话题。
- 六轴 big/sky 抓取序列仍不可执行；本轮不加天空序列，任务层先交付选帧能力。

## 后续探索（侧抓，未采纳）

新增仅仿真用的 `robotic_arm_sim_wide.urdf/xml`、`scene_vision_stereo_wide.xml`
和 `arm_controller_test_sim.launch.py` 的 `urdf_path` 覆盖（默认空）。搜索了
180 个侧抓 IK、253 个侧面接触偏移、362 个顶面偏移，最终位姿全部与周围块碰撞；
joint_move 残差 0.52 rad。4+2 布局过密，无碰撞位姿不存在，未建单块场景，
保持现状。
