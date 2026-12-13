/**
 * @file cart_motion.hpp
 * @brief 笛卡尔空间运动组件（cart_move / admittance_move / cart_waypoints）
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>

#include "steps/common/clock.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

class CartMotion {
public:
    CartMotion(IFrameProvider& frames, ITrajectorySink& trajectory, StateWaiter& states, ITaskClock& clock,
               CartesianReference& reference, rclcpp::Logger logger);

    /// cart_move / admittance_move：相对当前末端位姿的位移
    StepResult run_task_space_move(const Step& step, const std::string& state_name);

    /// cart_waypoints：笛卡尔多路点轨迹
    StepResult run_cart_waypoints(const Step& step);

private:
    IFrameProvider& frames_;
    ITrajectorySink& trajectory_;
    StateWaiter& states_;
    ITaskClock& clock_;
    CartesianReference& reference_;
    rclcpp::Logger logger_;
};