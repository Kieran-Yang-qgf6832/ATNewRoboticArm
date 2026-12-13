/**
 * @file timed_state_motion.hpp
 * @brief teach / measure 共用的定时状态组件
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>

#include "steps/common/clock.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"

class TimedStateMotion {
public:
    TimedStateMotion(StateWaiter& states, ITaskClock& clock, rclcpp::Logger logger);

    StepResult run_timed_state(const Step& step, const std::string& state_name);

private:
    StateWaiter& states_;
    ITaskClock& clock_;
    rclcpp::Logger logger_;
};