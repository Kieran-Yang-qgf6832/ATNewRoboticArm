#pragma once

// 仅由各状态的 .cpp 包含：提供工厂完整定义、共享 helper 与实时日志常量。

#include "arm_fsm_factory.hpp"
#include "arm_fsm_helpers.hpp"
#include "log_throttle.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>

#include <rclcpp/duration.hpp>
#include <rclcpp/rclcpp.hpp>

#include <robot_msgs/contracts.hpp>
#include <robot_msgs/msg/vector.hpp>

using namespace arm_fsm_detail;
