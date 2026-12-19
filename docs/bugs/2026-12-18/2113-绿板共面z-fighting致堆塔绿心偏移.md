# 绿板共面 z-fighting 致堆塔绿心偏移

- 日期：2026-12-18 21:13
- 严重度：高（绿心水平误差 85.97 mm，堆塔第一步 `stack_place` 不可达失败）
- 状态：已修（仿真侧绿板顶面抬高 1 mm；离线 PASS；全流程暴露的新问题另案）
- 相关：[ADR 2026-12-18/1500 视觉交接与堆塔双模式](../../adr/2026-12-18/1500-视觉交接与堆塔双模式.md)、
  [changelog 2026-12-18/1500 视觉双模式与堆塔循环](../../changelog/2026-12-18/1500-视觉双模式与堆塔循环.md)

## 现象

验证 6 个未推送的待验证提交时，`check_pick_back_place_front_scene.py` 报 FAIL：
绿色中心检测为 `[0.8327, 0.1765, 0]`，与真值 `(0.75, 0.20)` 水平误差
**85.97 mm**（门槛 20 mm，历史值 5.12 mm）。headless 堆塔仿真在 step #4
`stack_place` layer 0 失败：视觉目标 `[0.833, 0.177, 0.489]`，控制器预检判定
不可达（最近可达位姿仍差 0.026883 m），`task_runner` 退出码 1。

## 根因

1. **场景几何共面**：地面 plane `pos="0 0 0"`，绿色板 `pos z=-0.001`、
   `size_z=0.001`，顶面也恰好在 `z=0`。MuJoCo 渲染时两个共面表面深度值竞争，
   产生 z-fighting；左目图中同一块绿区被切成 3 个不连通分量（面积
   1244 / 1581 / 1538 px，质心约 `(407,349)` / `(358,369)` / `(474,366)`）。
2. **视觉算法假设被破坏**：`46f871e` 把绿心检测从「全掩码包围盒中心」改为
   「取离图像主点最近的连通域，且只用该域像素」。同一物理绿区的 3 个碎片被当成
   3 个候选，取最近的一块得到 `(0.8327, 0.1765)`；旧算法用三块并集的包围盒中心，
   仍得到 `(0.7551, 0.2008)`，误差 5.12 mm。
3. **对照实验确认**：重新编译 MJCF 后，地面 plane 下移 1 cm、删除地面 plane、
   绿板抬高 0.2 mm 三种情况都让绿区恢复为单一连通域，两种算法误差分别为
   2.13 / 2.36 / 3.36 mm。因此根因是渲染共面，不是 HSV 阈值或相机噪声。

## 处理

1. `src/view/scripts/generate_pick_back_place_front_scene.py` 的
   `GROUND_PATCH.position.z` 由 `-0.001` 改为 `0.000`，绿板顶面抬至 `z=0.001`，
   与地面 plane 分离 1 mm；`half_extents` 保持不变。
2. 重新生成 `scene_vision_stereo_pick_back_place_front.xml` 与
   `stereo_truth/scene_vision_stereo_pick_back_place_front.json`，truth 的
   `ground_patch.center` 同步为 `z=0`。
3. 检测反投影平面保持 `GROUND_PLANE_Z=0`；不改视觉算法、`TargetFace` 的 z 契约、
   任务快照与控制器参数。

## 验证

- `check_pick_back_place_front_scene.py`：**PASS**，绿心
  `[0.7573, 0.2000, 0.0]`、误差 **7.30 mm**（≤20 mm）。
- 安装目录的 MJCF 是源码 symlink，仿真运行时读到同一份修复后场景。
- headless 堆塔仿真：原先 `stack_place` 不可达失败消失；layer 0 的抓取、搬运、
  放置成功，hold weld 锁定块心 `[0.7569, 0.2003, 0.1742]`。

## 残留问题

- 全流程仍未通过：第二轮 `box_look` 读到 `layer_key=3`，`stack_pick` 只接受
  0–2，报 `invalid layer_key 3` 后 `task_runner` 退出码 1。该问题此前被第一步
  失败掩盖，另案排查。
- 绿板抬高 1 mm 后仍按 `z=0` 反投影，带来约 7 mm 水平偏差；在 20 mm 门槛内，
  未为此改检测平面或消息契约。
