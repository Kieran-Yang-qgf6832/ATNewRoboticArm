cmake_minimum_required(VERSION 3.8)
project(arm_controller)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(PkgConfig REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_interface REQUIRED)
find_package(hardware_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pinocchio REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(robot_msgs REQUIRED)
# robot_msgs 导出 rosidl targets，ament_target_dependencies 在 modern 模式下只取 target
# 的 INTERFACE include（<prefix>/include/robot_msgs）；自定义 contracts.hpp 装在
# <prefix>/include/robot_msgs/contracts.hpp，需要 <prefix>/include 这一项。
include_directories(${robot_msgs_INCLUDE_DIRS})
find_package(std_msgs REQUIRED)
# ~/joint_command 用 sensor_msgs/JointState 发布下发的关节命令（供 rosbag 与 /joint_states 对齐）
find_package(sensor_msgs REQUIRED)
find_package(ament_index_cpp REQUIRED)
# 关节标定解析（臂型总配置的 calibration 段）。与 tasks 包同样的写法：
# yaml_cpp_vendor 只提供定位信息，库本身仍需 find_package(yaml-cpp)。
find_package(yaml_cpp_vendor REQUIRED)
find_package(yaml-cpp REQUIRED)
pkg_check_modules(LIBUSB REQUIRED IMPORTED_TARGET libusb-1.0)

set(LIBCMAES_BUILD_SHARED_LIBS OFF CACHE BOOL "" FORCE)
set(LIBCMAES_BUILD_PYTHON OFF CACHE BOOL "" FORCE)
set(LIBCMAES_BUILD_TESTS OFF CACHE BOOL "" FORCE)
set(LIBCMAES_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
set(LIBCMAES_USE_OPENMP OFF CACHE BOOL "" FORCE)
set(LIBCMAES_ENABLE_SURROG OFF CACHE BOOL "" FORCE)
add_subdirectory(
  ${CMAKE_CURRENT_SOURCE_DIR}/../../third_party/libcmaes
  ${CMAKE_CURRENT_BINARY_DIR}/libcmaes
  EXCLUDE_FROM_ALL
)

if(BUILD_TESTING)
  find_package(ament_lint_auto REQUIRED)
  # 有意跳过 copyright/cpplint：源码尚未统一版权头，且 cpplint 在本环境依赖 git 元数据；
  # 贸然开启会产生大量既有失败。见 docs/quality/2026-11-28/工程原则符合性审计.md EQ-6。
  set(ament_cmake_copyright_FOUND TRUE)
  set(ament_cmake_cpplint_FOUND TRUE)
  ament_lint_auto_find_test_dependencies()
  find_package(ament_cmake_gtest REQUIRED)
  add_test(NAME waypoint_planner_test COMMAND waypoint_planner_test)
  add_test(NAME base_compensator_test COMMAND base_compensator_test)
  ament_add_gtest(payload_dynamics_test tools/payload_dynamics_test.cpp)
  target_link_libraries(payload_dynamics_test arm_controller)
  target_compile_definitions(payload_dynamics_test PRIVATE
    ARM_MODEL_DIR="${CMAKE_CURRENT_SOURCE_DIR}/../arm_model/model")
endif()

pluginlib_export_plugin_description_file(controller_interface arm_ctrl_plugin.xml)
pluginlib_export_plugin_description_file(controller_interface sim_pid_plugin.xml)
pluginlib_export_plugin_description_file(hardware_interface arm_real_plugin.xml)

add_library(arm_controller SHARED
  controller/src/controller.cpp
  controller/src/solve_ik_service.cpp
  controller/src/sim_pid_controller.cpp
  controller/src/arm_real_interfaces.cpp
  arm/arm_fsm.cpp
  arm/arm_fsm_helpers.cpp
  arm/hold_gravity_feedforward.cpp
  arm/idel_state.cpp
  arm/reset_state.cpp
  arm/cart_traj_state.cpp
  arm/joint_traj_state.cpp
  arm/servo_state.cpp
  arm/admittance_state.cpp
  arm/teach_pendant_state.cpp
  arm/paramter_measure_state.cpp
  arm/inertial_hold_state.cpp
  arm/default6dof_task.cpp
  arm/default4dof_task.cpp
  arm/xz_axis2d_task.cpp
  arm/task_mapping_factory.cpp
  arm/model_from_urdf.cpp
  lib/calculate/arm.cpp
  lib/calculate/base_compensator.cpp
  lib/calculate/kinematic.cpp
  lib/calculate/trajectory.cpp
  lib/calculate/waypoint_trajectory.cpp
  lib/cdc_trans/cdc_trans.cpp
  lib/paramter_identify/excitation_trajectory.cpp
  lib/paramter_identify/fourier_trajectory.cpp
  lib/paramter_identify/paramter_identify.cpp
)

target_include_directories(arm_controller PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/controller/inc>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/arm>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lib/calculate>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lib/cdc_trans>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lib/fsm>
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/lib/paramter_identify>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(
  arm_controller
  rclcpp
  rclcpp_lifecycle
  controller_interface
  pluginlib
  hardware_interface
  robot_msgs
  std_msgs
  sensor_msgs
  ament_index_cpp
  kdl_parser
  orocos_kdl
  yaml_cpp_vendor
)

target_compile_definitions(arm_controller PRIVATE PINOCCHIO_WITH_COLLISION)

target_link_libraries(arm_controller
  Eigen3::Eigen
  pinocchio::pinocchio
  # O12：激励轨迹的连杆间/连杆-地面碰撞限制要用 pinocchio 的几何与距离查询（底层是 coal，
  # 即 hpp-fcl 的继任者）。pinocchio_collision 会自动带上 coal::coal 与
  # PINOCCHIO_WITH_COLLISION 编译定义；没有这个宏，GeometryData 的 collisionResults /
  # distanceResults 成员在头文件里根本不存在。
  pinocchio::pinocchio_collision
  PkgConfig::LIBUSB
  libcmaes::cmaes
  yaml-cpp::yaml-cpp
)

install(TARGETS arm_controller
LIBRARY DESTINATION lib)

# 逆解器离线基准：只用于扫描信赖域 / LM 参数，不参与控制器运行，因此不安装。
add_executable(ik_benchmark tools/ik_benchmark.cpp)
target_link_libraries(ik_benchmark arm_controller)
ament_target_dependencies(ik_benchmark rclcpp)

# 正运动学打印工具：用于与 TF 逐项对比，排查 docs/bugs.md O1。同样不安装。
add_executable(fk_dump tools/fk_dump.cpp)
target_link_libraries(fk_dump arm_controller)
ament_target_dependencies(fk_dump rclcpp)

# 单次逆解复现工具：用给定的目标与初值跑一次 IK，离线复现仿真失败用例。同样不安装。
add_executable(ik_solve tools/ik_solve.cpp)
target_link_libraries(ik_solve arm_controller)
ament_target_dependencies(ik_solve rclcpp)

# 实机接口关节数校验：不连硬件，验证关节数与 MCU 通信帧不符时拒绝启动。同样不安装。
add_executable(arm_real_joint_count_test tools/arm_real_joint_count_test.cpp)
target_link_libraries(arm_real_joint_count_test arm_controller)
ament_target_dependencies(arm_real_joint_count_test rclcpp hardware_interface)

# 实机单关节点动标定：确认臂型总配置 calibration 段里的 dir/zero。同样不安装。
add_executable(joint_calibrate tools/joint_calibrate.cpp)
target_link_libraries(joint_calibrate arm_controller yaml-cpp::yaml-cpp)
ament_target_dependencies(joint_calibrate rclcpp sensor_msgs robot_msgs rcl_interfaces ament_index_cpp)

# 多路点 C3 轨迹规划器的离线自检：只用 Eigen，不涉及 ROS 实时路径。同样不安装。
add_executable(waypoint_planner_test tools/waypoint_planner_test.cpp)
target_link_libraries(waypoint_planner_test arm_controller)

# 基座位姿补偿的离线数值自检：解析速度/加速度 vs 中心差分，卡住坐标系与二阶项错误。同样不安装。
add_executable(base_compensator_test tools/base_compensator_test.cpp)
target_link_libraries(base_compensator_test arm_controller)


install(
  FILES
    arm_ctrl_plugin.xml
    sim_pid_plugin.xml
    arm_real_plugin.xml
  DESTINATION share/${PROJECT_NAME}
)

# 臂型总配置：URDF 里通过 $(find arm_controller)/config/arms/<类型>.yaml 引用。
install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

install(DIRECTORY controller/inc/
  DESTINATION include)

install(DIRECTORY arm/
  DESTINATION include/arm_controller
  FILES_MATCHING PATTERN "*.hpp")

install(DIRECTORY lib/calculate/
  DESTINATION include/arm_controller
  FILES_MATCHING PATTERN "*.hpp")

install(DIRECTORY lib/fsm/
  DESTINATION include/arm_controller
  FILES_MATCHING PATTERN "*.hpp")

install(DIRECTORY lib/paramter_identify/
  DESTINATION include/arm_controller/paramter_identify
  FILES_MATCHING PATTERN "*.hpp")

ament_package()
