/**
 * @file box_motion.hpp
 * @brief box_move 组件：读取视觉目标面并执行位置约束运动
 */

#pragma once

#include <memory>
#include <string>

#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "modules/box_target.hpp"
#include "steps/common/clock.hpp"
#include "steps/common/position_motion.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

struct BoxMotionConfig {
    std::string frame{"target_face"};
    double tool_offset{0.039};
    double target_timeout{5.0};
    double max_age{0.5};
    double snapshot_drift_tolerance{0.01};
    bool box_move_tool_axis{true};
    robot_msgs::tool_axis::ToolAxis tool_axis{robot_msgs::tool_axis::ToolAxis::PlusZ};
    bool require_fresh_stamp{true}; ///< 要求目标 stamp 不早于本次 acquire 开始
};

class BoxMotion {
public:
    BoxMotion(ITargetFaceProvider& targets, IFrameProvider& frames, PositionMotion& position, ITaskClock& clock,
              rclcpp::Clock::SharedPtr ros_clock, rclcpp::Logger logger, BoxMotionConfig config,
              BoxTargetStore* target_store = nullptr);

    StepResult run_box_move(const Step& step);

private:
    ITargetFaceProvider& targets_;
    IFrameProvider& frames_;
    PositionMotion& position_;
    ITaskClock& clock_;
    rclcpp::Clock::SharedPtr ros_clock_;
    rclcpp::Logger logger_;
    BoxMotionConfig config_;
    std::unique_ptr<BoxTargetResolver> resolver_;
    BoxTargetStore* target_store_{nullptr};
};