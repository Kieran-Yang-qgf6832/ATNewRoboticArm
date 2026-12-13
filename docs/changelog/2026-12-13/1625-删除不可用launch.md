# 删除不可用 launch 入口

- 日期：2026-12-13 16:25
- 类型：删除 / 清理

## 变化

- 删除 `src/launch_pack/launch/arm_mujoco_sim.launch.py`：早期 MuJoCo 仿真入口，引用了不在本工作区的 `arm_calc` 包，启动必失败；功能已由 `arm_controller_test_sim.launch.py` 覆盖。
- 删除 `src/launch_pack/launch/arm_static_display.launch.py`：纯显示入口，读取不存在的 `arm` 包（模型包实际为 `arm_model`），启动抛 `PackageNotFoundError`。
- 清理 `install/launch_pack/share/launch_pack/launch/` 下对应的失效软链接。

## 影响与迁移

- 两个入口均未被 `docs/execute/` 运行指南、脚本或其它 launch 引用，删除不影响仿真、实机与任务链路。
- 查看 URDF 模型可改用 `launch_pack/launch/arm_controller_test_sim.launch.py show_rviz:=true`（需 MuJoCo），或自行组合 `robot_state_publisher` + `joint_state_publisher_gui` + RViz。
- 历史质量审计（`docs/quality/2026-11-28`）与缺陷记录中的引用保留为当时事实，不做修改。

## 验证

- `python3 -m py_compile src/launch_pack/launch/*.py`：通过。
- `python3 docs/tools/check_docs.py`：通过。
- `ls src/launch_pack/launch/`：仅保留 8 个项目在用入口。