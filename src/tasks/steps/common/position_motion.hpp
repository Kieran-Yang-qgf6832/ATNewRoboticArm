/**
 * @file position_motion.hpp
 * @brief 位置约束运动组件（pos_move，box_move 复用其执行路径）
 */

#pragma once

#include <functional>

#include <rclcpp/logger.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "steps/common/clock.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

struct PositionMotionConfig {
    robot_msgs::tool_axis::ToolAxis tool_axis{robot_msgs::tool_axis::ToolAxis::PlusZ};
    double axis_tolerance_deg{5.0};
};

struct PositionMoveOptions {
    bool strict_position{false};
    double position_pass_tolerance{0.0};
};

class PositionMotion {
public:
    PositionMotion(IFrameProvider& frames, ITrajectorySink& trajectory, StateWaiter& states, ITaskClock& clock,
                   CartesianReference& reference, rclcpp::Logger logger, PositionMotionConfig config,
                   std::function<void(const std::string&)> status_sink = {});

    StepResult run_position_move(const Step& step, const PositionMoveOptions& options = {});

private:
    IFrameProvider& frames_;
    ITrajectorySink& trajectory_;
    StateWaiter& states_;
    ITaskClock& clock_;
    CartesianReference& reference_;
    rclcpp::Logger logger_;
    PositionMotionConfig config_;
    std::function<void(const std::string&)> status_sink_;
};