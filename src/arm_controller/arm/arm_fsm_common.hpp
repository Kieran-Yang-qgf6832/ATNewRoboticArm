#pragma once

/**
 * @file arm_fsm_common.hpp
 * @brief FSM 状态类的公共包含与前向声明，供各状态头文件复用
 *
 * 保留原 arm_fsm.hpp 的 include 传递性，避免各状态头文件重复声明依赖。
 */


#include "fourier_trajectory.hpp"
#include "fsm.hpp"

#include <any>
#include <atomic>
#include <cstddef>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <Eigen/Geometry>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/time.hpp>

#include "base_compensator.hpp"
#include "base_motion_provider.hpp"
#include "excitation_trajectory.hpp"
#include "paramter_identify.hpp"
#include "task.hpp"
#include "trajectory.hpp"
#include "waypoint_trajectory.hpp"

#include <robot_msgs/msg/admittance_cmd.hpp>
#include <robot_msgs/msg/base_motion_state.hpp>
#include <robot_msgs/msg/idel_status.hpp>
#include <robot_msgs/msg/cart_traj_cmd.hpp>
#include <robot_msgs/msg/cart_traj_status.hpp>
#include <robot_msgs/msg/inertial_hold_status.hpp>
#include <robot_msgs/msg/joint_traj_cmd.hpp>
#include <robot_msgs/msg/servo_ctrl_cmd.hpp>
#include <robot_msgs/msg/waypoint_traj_cmd.hpp>
#include <std_msgs/msg/float64.hpp>

// 基座运动的共享词汇在 arm_controller 命名空间下，而本文件的 FSM 类都在全局命名空间，
// 这里用 using 声明引入，避免每个成员声明都写限定名。
using arm_controller::BaseCompensator;
using arm_controller::BaseMotionSample;

class FSMArmControlFactory;
