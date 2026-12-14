cmake_minimum_required(VERSION 3.8)
project(launch_pack)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 有意跳过 copyright/cpplint：本包只有 launch/配置工具，目前没有统一版权头；
  # 贸然开启会产生既有失败。见 docs/quality/2026-11-28/工程原则符合性审计.md EQ-6。
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
endif()

install(
  DIRECTORY launch config rviz 
  DESTINATION share/${PROJECT_NAME}
)

# rosbag 出图工具：读 .ros/ros2bags 下的 bag，把关节命令/状态画成逐关节 PNG。
# RENAME 去掉 .py，ros2 run 在 Linux 下要求文件名与命令名一致（同 tasks/waypoint_check）。
install(PROGRAMS tools/plot_rosbag.py
  DESTINATION lib/${PROJECT_NAME}
  RENAME plot_rosbag
)

# 六轴交接区抓取-搬运-堆叠一键演示：后台仿真/视觉 + 前台 task_runner 交互。
install(PROGRAMS scripts/handover_pick_place_demo.sh
  DESTINATION lib/${PROJECT_NAME}
  RENAME handover_pick_place_demo
)

ament_package()
