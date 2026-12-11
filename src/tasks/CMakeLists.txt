cmake_minimum_required(VERSION 3.8)
project(tasks)

if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(robot_msgs REQUIRED)
# robot_msgs 同时导出 rosidl targets：ament_target_dependencies 在 modern CMake 模式下
# 只取这些 target 的 INTERFACE include（<prefix>/include/robot_msgs），而自定义
# contracts.hpp 装在 <prefix>/include/robot_msgs/contracts.hpp，需要 <prefix>/include
# 这一项。ament_export_include_directories 导出的变量在 modern 模式下会被忽略，
# 所以这里显式补上（2026-11-30 修复 install 布局后暴露）。
include_directories(${robot_msgs_INCLUDE_DIRS})
find_package(std_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
# yaml-cpp：yaml_cpp_vendor 只提供 CMake 定位信息，库本身仍需 find_package(yaml-cpp)；
# 本机 vendor 的 ExternalProject 未构建，实际链接到系统 libyaml-cpp-dev (0.8.0)。
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
# joint_console 的 Qt5 输入窗口（步骤 ui: true）。Ubuntu 24.04 上由 qtbase5-dev 提供。
find_package(Qt5 REQUIRED COMPONENTS Widgets)

# 任务层核心库：
#   context/  —— 与 arm_controller 的 ROS 接口封装（参数服务 / 话题 / TF）
#   executor/ —— 配置驱动的任务执行器（步骤解析、校验、执行）
# 任务定义在 config/tasks.yaml，新增任务不需要改本文件。
add_library(tasks_core STATIC
  context/task_context.cpp
  executor/box_orientation.cpp
  executor/step_types.cpp
  executor/task_executor.cpp
  executor/joint_console_ui.cpp
)

target_include_directories(tasks_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/context>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/executor>
)

ament_target_dependencies(tasks_core
  rclcpp
  rcl_interfaces
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  robot_msgs
  std_msgs
  ament_index_cpp
  yaml_cpp_vendor
)

# 注意：ament_target_dependencies 内部使用 plain 签名调用 target_link_libraries，
# 因此这里必须同样使用 plain 签名，不能写 PUBLIC/PRIVATE。
target_link_libraries(tasks_core yaml-cpp::yaml-cpp Qt5::Widgets)

# 任务层入口
add_executable(task_runner src/task_runner.cpp)
target_link_libraries(task_runner tasks_core yaml-cpp::yaml-cpp Qt5::Widgets)
ament_target_dependencies(task_runner
  rclcpp
  rcl_interfaces
  sensor_msgs
  geometry_msgs
  tf2
  tf2_ros
  robot_msgs
  std_msgs
  ament_index_cpp
  yaml_cpp_vendor
)

# 任务配置：运行时由 task_runner 的 tasks_config 参数指向该文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(TARGETS tasks_core
  ARCHIVE DESTINATION lib
)

install(TARGETS
  task_runner
  DESTINATION lib/${PROJECT_NAME}
)

# 多路点轨迹仿真验收工具（纯 Python），安装名去掉 .py 以便 `ros2 run tasks waypoint_check`
install(PROGRAMS tools/waypoint_check.py DESTINATION lib/${PROJECT_NAME} RENAME waypoint_check)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_box_orientation test/test_box_orientation.cpp)
  target_link_libraries(test_box_orientation tasks_core)
endif()

ament_package()
