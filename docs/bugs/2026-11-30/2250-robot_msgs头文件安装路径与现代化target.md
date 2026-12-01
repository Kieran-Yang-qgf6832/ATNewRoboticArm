# robot_msgs 头文件安装多一层，重建后 `contracts.hpp` 找不到

- 时间：2026-11-30 22:50
- 组件：`robot_msgs` · `CMakeLists.txt`；消费方 `tasks` / `arm_controller` / `arm_base_motion`
- 触发场景：重新构建 install 树（`colcon build --packages-select robot_msgs tasks`）

## 现象

```
src/tasks/context/task_context.hpp:35:10: fatal error: robot_msgs/contracts.hpp: 没有那个文件或目录
```

与此同时 `ros2 launch` 直接失败：

```
ModuleNotFoundError: No module named 'launch_pack'
ModuleNotFoundError: No module named 'robot_contracts'
```

旧构建产物仍在时不会暴露：只有重新编译的头文件 / 缺失的 Python 安装目录才会触发。

## 根因

1. `install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})`：`include/` 下已经是
   `robot_msgs/`，安装后变成 `<prefix>/include/robot_msgs/robot_msgs/contracts.hpp`。
   旧构建之所以能编译，是因为 rosidl 导出的 include 根恰好是
   `<prefix>/include/robot_msgs`，`#include <robot_msgs/contracts.hpp>` 歪打正着命中了
   多出来的那一层。
2. 改成正确布局 `<prefix>/include/robot_msgs/contracts.hpp` 后，消费方仍拿不到
   `<prefix>/include`：`ament_target_dependencies` 在 modern CMake 模式下只使用包导出的
   targets 的 `INTERFACE_INCLUDE_DIRECTORIES`（rosidl 的目标只带 `include/robot_msgs`），
   会忽略 `ament_export_include_directories()` 导出的 `*_INCLUDE_DIRS`。
3. `install/launch_pack/lib/python3.12/site-packages` 与
   `install/robot_msgs/.../site-packages` 缺失（launch_pack 与 robot_contracts 模块），
   重新构建对应包后恢复。

## 修复

- `src/robot_msgs/CMakeLists.txt`：改为 `install(DIRECTORY include/ DESTINATION include)`。
- `src/tasks`、`src/arm_controller`、`src/arm_base_motion`：`find_package(robot_msgs)` 后
  显式 `include_directories(${robot_msgs_INCLUDE_DIRS})`，把 `<prefix>/include` 补进编译
  include 根。
- 重新构建 `launch_pack`、`robot_msgs`、`tasks`，恢复 Python 模块安装。

## 验证

- `colcon build --packages-select robot_msgs tasks arm_controller` 通过；
  `arm_base_motion` 因本机 `_.pixi` Python 缺 `catkin_pkg`，需
  `--cmake-force-configure -DPython3_EXECUTABLE=/usr/bin/python3` 构建（环境问题，与本缺陷无关）。
- `python3 -c "import robot_contracts, launch_pack"` 两个模块均能导入。
- 四轴 `arm_task_sim.launch.py arm_type:=4dof` 跑 `reset_only` / `reset_then_joint` 退出码 0。
