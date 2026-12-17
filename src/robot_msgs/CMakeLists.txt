cmake_minimum_required(VERSION 3.5)
project(robot_msgs VERSION 3.0.0)

set(CMAKE_EXPORT_COMPILE_COMMANDS ON)


find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/MotorCmd.msg"
  "msg/MotorState.msg"
  "msg/AdmittanceCmd.msg"
  "msg/ServoCtrlCmd.msg"
  "msg/CartTrajCmd.msg"
  "msg/JointTrajCmd.msg"
  "msg/Vector.msg"
  "msg/TargetFace.msg"
  "msg/WaypointTrajCmd.msg"
  "msg/BaseMotionState.msg"
  "msg/InertialHoldStatus.msg"
  "msg/IdelStatus.msg"
  "msg/CartTrajStatus.msg"
  "srv/SolveIK.srv"
  "srv/SetDetectionMode.srv"
  DEPENDENCIES builtin_interfaces std_msgs geometry_msgs sensor_msgs
)
# include/ 下已经是 robot_msgs/，DESTINATION 再拼 ${PROJECT_NAME} 会得到
# include/robot_msgs/robot_msgs/contracts.hpp，任何 #include <robot_msgs/contracts.hpp>
# 都找不到（2026-11-30 重建 install 树后暴露）。
install(DIRECTORY include/ DESTINATION include)
install(FILES contracts.yaml DESTINATION share/${PROJECT_NAME})
ament_python_install_package(robot_contracts)

ament_export_include_directories(include)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
