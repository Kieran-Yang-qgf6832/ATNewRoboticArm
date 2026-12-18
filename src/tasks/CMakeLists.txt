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
#   task_manager/ —— Task 注册、加载、校验、调度
#   steps/        —— 每类 Step 的 handler 与默认配置；common/ 为多 Step 复用的执行器
#   modules/      —— 无 I/O 的领域能力（验收、几何、目标解析）
#   adapters/     —— arm_controller 通信适配
#   context/      —— 窄接口与 TaskContext
#   ui/           —— joint_console 输入实现（Qt 部分单独在 tasks_console_ui）
add_library(tasks_core STATIC
  adapters/controller/controller_state_client.cpp
  adapters/controller/detection_mode_client.cpp
  adapters/controller/frame_provider.cpp
  adapters/controller/ik_client.cpp
  adapters/controller/joint_state_provider.cpp
  adapters/controller/target_face_provider.cpp
  adapters/controller/tool_command_publisher.cpp
  adapters/controller/trajectory_sink.cpp
  context/task_context.cpp
  modules/box_orientation.cpp
  modules/box_target.cpp
  modules/motion_common.cpp
  modules/motion_math.cpp
  modules/pregrasp_planner.cpp
  modules/verify/motion_verifier.cpp
  steps/common/cart_motion.cpp
  steps/common/clock.cpp
  steps/common/joint_console_motion.cpp
  steps/common/joint_motion.cpp
  steps/common/box_motion.cpp
  steps/common/position_motion.cpp
  steps/common/timed_state_motion.cpp
  steps/box_move/box_move_handler.cpp
  steps/box_pregrasp/box_pregrasp_handler.cpp
  steps/box_look/box_look_handler.cpp
  steps/vision_mode/vision_mode_handler.cpp
  steps/stack_pick/stack_pick_handler.cpp
  steps/stack_place/stack_place_handler.cpp
  steps/handover_select/handover_select_handler.cpp
  steps/place_back/place_back_handler.cpp
  steps/cart_move/task_space_move_handler.cpp
  steps/cart_waypoints/cart_waypoints_handler.cpp
  steps/idel/idel_handler.cpp
  steps/joint_console/joint_console_handler.cpp
  steps/joint_move/joint_move_handler.cpp
  steps/joint_waypoints/joint_waypoints_handler.cpp
  steps/measure/measure_handler.cpp
  steps/pos_move/pos_move_handler.cpp
  steps/reset/reset_handler.cpp
  steps/teach/teach_handler.cpp
  steps/tool/tool_handler.cpp
  steps/vision/vision_handler.cpp
  steps/wait/wait_handler.cpp
  task_manager/step_registry.cpp
  task_manager/step_types.cpp
  task_manager/payload_types.cpp
  task_manager/task_config_loader.cpp
  task_manager/task_manager.cpp
  ui/joint_console/stdin_console_input.cpp
)

target_include_directories(tasks_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}>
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
target_link_libraries(tasks_core yaml-cpp::yaml-cpp)

# Qt5 交互输入组件：与 tasks_core 分离，核心库在无 GUI 环境也能构建/测试。
add_library(tasks_console_ui STATIC
  ui/joint_console/console_input_factory_qt.cpp
  ui/joint_console/qt_console_input.cpp
  ui/joint_console/console_input_ui.cpp
)
target_include_directories(tasks_console_ui PRIVATE
  ${CMAKE_CURRENT_SOURCE_DIR}
)
target_link_libraries(tasks_console_ui tasks_core Qt5::Widgets)

# 任务层入口
add_executable(task_runner src/task_runner.cpp)
target_link_libraries(task_runner tasks_core tasks_console_ui yaml-cpp::yaml-cpp Qt5::Widgets)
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

# 任务入口与全局配置：运行时由 task_runner 的 tasks_config 参数指向入口文件
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

# 每个 Task 一个 YAML 文件，按臂型分目录
install(DIRECTORY tasks
  DESTINATION share/${PROJECT_NAME}
)

# 各步骤组件的默认配置（step 默认 < 全局配置 < 任务步骤字段）
install(DIRECTORY steps/
  DESTINATION share/${PROJECT_NAME}/config/steps
  FILES_MATCHING PATTERN "*.yaml"
)

install(TARGETS tasks_core tasks_console_ui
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
  ament_add_gtest(test_step_registry test/test_step_registry.cpp)
  target_link_libraries(test_step_registry tasks_core)
  ament_add_gtest(test_parse_step test/test_parse_step.cpp)
  target_link_libraries(test_parse_step tasks_core)
  ament_add_gtest(test_handler_validation test/test_handler_validation.cpp)
  target_link_libraries(test_handler_validation tasks_core)
  ament_add_gtest(test_handler_run test/test_handler_run.cpp)
  target_link_libraries(test_handler_run tasks_core)
  ament_add_gtest(test_handover_steps test/test_handover_steps.cpp)
  target_link_libraries(test_handover_steps tasks_core)
  ament_add_gtest(test_box_target test/test_box_target.cpp)
  target_link_libraries(test_box_target tasks_core)
  ament_add_gtest(test_pregrasp_planner test/test_pregrasp_planner.cpp)
  target_link_libraries(test_pregrasp_planner tasks_core)
  ament_add_gtest(test_motion_verifier test/test_motion_verifier.cpp)
  target_link_libraries(test_motion_verifier tasks_core)
  ament_add_gtest(test_task_config_loader test/test_task_config_loader.cpp)
  target_link_libraries(test_task_config_loader tasks_core)
  ament_add_gtest(test_vision_handler test/test_vision_handler.cpp)
  target_link_libraries(test_vision_handler tasks_core)
  ament_add_gtest(test_payload_types test/test_payload_types.cpp)
  target_link_libraries(test_payload_types tasks_core)
endif()

ament_package()
