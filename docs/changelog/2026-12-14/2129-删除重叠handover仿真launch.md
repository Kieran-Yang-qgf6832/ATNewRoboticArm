# 删除重叠 handover 仿真 launch

- 日期：2026-12-14 21:29
- 类型：删除 / 清理

## 变化

- 删除 `src/launch_pack/launch/handover_pick_place_sim.launch.py`：与
  `ros2 run launch_pack handover_pick_place_demo`（`scripts/handover_pick_place_demo.sh`）
  重叠，均为六轴交接区抓取-搬运-堆叠演示；脚本入口额外保证 `task_runner` 在前台，
  `handover_select` 的 `1/2/q` 终端交互可用。
- 删除 `src/launch_pack/launch/handover_pregrasp_sim.launch.py`：与通用
  `arm_task_vision_sim.launch.py` 的参数组合重叠，后者可覆盖同一六轴 pregrasp 场景、
  `handover_box_pregrasp` 序列与空控制器 overlay。
- 清理 `install/launch_pack/share/launch_pack/launch/` 下对应的软链接。

## 影响与迁移

- 六轴抓取-搬运-堆叠交互演示统一使用 `ros2 run launch_pack handover_pick_place_demo`；
- `handover_box_pregrasp` 验收改用 `arm_task_vision_sim.launch.py` 显式传参，
  完整命令见 `docs/execute/05-任务层与序列/sequences/handover_box_pregrasp.md`；
- 历史 ADR、缺陷记录与 changelog 中对两个 launch 的引用保留为当时事实，不做修改。

## 验证

- `./build.sh --packages-select launch_pack`：通过。
- `python3 -m py_compile src/launch_pack/launch/*.py`：通过。
- `python3 docs/tools/check_docs.py`：通过。