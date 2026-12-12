# box_pregrasp 十厘米外侧点超出实机 joint5 行程

- 日期：2026-12-12 20:10
- 严重度：高（自动 pregrasp 在 near-side frontal 目标上不可执行；实机 10 cm 预抓取需求不成立）
- 状态：已定位；仿真专用 profile 绕过，实机未解决
- 相关：[ADR 2026-12-12/1916 box_move 前自动 pregrasp](../../adr/2026-12-12/1916-box_move自动pregrasp.md)、
  [O43 minus_z 工具轴目标姿态与短弧路径](../2026-12-11/2035-minus_z工具轴目标与短弧路径.md)、
  [O44 cart_traj 预检超时](../2026-12-11/2146-cart_traj预检超时导致轨迹时钟跳过起点.md)

## 现象

2026-12-12 20:00 左右，`handover_box_pregrasp` 在六轴 wide 双目场景
（`handover_pregrasp_sim.launch.py` 的前身配置）端到端运行：

1. `usb_stereo` 已检出 `target_face_big`，`valid=true`、`has_box=true`；
2. `box_pregrasp` 打印目标：
   - link6 goal `[0.288, 0.205, 0.525]`；
   - 箱外法线 `[-1.000, -0.008, 0.000]`；
   - 首选 10 cm 外侧点 `[0.188, 0.205, 0.525]`；
3. 91 个候选点（当前位置方向 + 箱外半球 8 方向 × 10 步）全部 IK 失败：
   `pregrasp search exhausted 91 IK attempt(s) within 0.10 m; code=1 ... residual=0.162130`.

## 根因

near-side frontal 面的 link6 目标离机器人很近，沿箱外法线再退 10 cm 会把末端推入
需要更大 joint5 行程的位形：

- 用现有 wide 模型（joint5 ±0.8）离线 `ik_solve`，静态 18 mm pregrasp 种子：
  残余 `0.0358 m / 2.03°`，迭代 200 次仍不可达；该静态点本身 joint5 = 0.728，
  已经接近 ±0.8 上限；
- 临时把 joint5 放宽到 ±1.2 后，同一 10 cm 点一次 `ik_solve` 即收敛：
  位置误差 `9.93e-4 m`、轴误差 `0.277°`，解为
  `joint5 = 0.997`；
- 实机/标准模型 joint5 只有 ±0.4（wide 仿真才放宽到 ±0.8）。

因此这不是 IK 种子、搜索方向或视觉目标的问题，而是**当前箱位与 10 cm 接近距离
共同要求的 joint5 超过实机行程**。静态 18 mm 点能到达，恰好是因为它没有要求额外的
10 cm 外侧折叠。

## 影响

- 在 near-side frontal 目标上，自动 `box_pregrasp` 会按设计失败并回退 idel；
- 若为了通过仿真验收而放宽 joint5，算法能跑通，但**不能推导到实机**；
- 远端箱位（x≈1.0）的同类 10 cm 点位置可达，但工具轴对齐仍差约 15°，也不可用。

## 绕过

- 新增仅用于仿真的 `robotic_arm_sim_pregrasp.urdf` /
  `robotic_arm_sim_pregrasp.xml`（joint5 ±1.2）与
  `handover_pregrasp_sim.launch.py`，生产/实机 profile 未修改；
- 该入口只验证「目标获取 → 10 cm 首选点 → 球面搜索 → SolveIK → joint_move」链路，
  不代表实机可执行。

## 待决策/可能修复

1. 调整 box 位置，使 10 cm 外侧点落入 joint5 允许范围（需重新测量可达箱位）；
2. 改用其他目标面（顶面/侧面）并验证工具轴、碰撞与可达性；
3. 重新定义近侧抓取的预抓取距离（例如允许 2–5 cm），或修改机械/关节行程；
4. 在实机上验证 joint5 的实际可用行程是否真的只有 ±0.4。

在上述决策前，`box_pregrasp` 对不可达目标保持失败语义，不静默回退到静态点。