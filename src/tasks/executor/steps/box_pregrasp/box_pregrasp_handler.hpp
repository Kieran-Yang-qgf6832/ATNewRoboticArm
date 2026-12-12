/**
 * @file box_pregrasp_handler.hpp
 * @brief box_pregrasp 步骤：视觉目标 → 自动 pregrasp → 关节空间运动
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "box_target.hpp"
#include "config/task_config.hpp"
#include "joint_motion.hpp"
#include "pregrasp_planner.hpp"
#include "step_handler.hpp"
#include "step_interfaces.hpp"

class BoxPregraspHandler : public StepHandler {
public:
    BoxPregraspHandler(BoxTargetResolver& target_resolver, BoxTargetStore& target_store,
                       PregraspPlanner& planner, JointMotion& joint_motion, IJointStateProvider& joints,
                       IFrameProvider& frames, const TaskConfig& config, bool box_move_tool_axis,
                       robot_msgs::tool_axis::ToolAxis tool_axis, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    BoxTargetResolver& target_resolver_;
    BoxTargetStore& target_store_;
    PregraspPlanner& planner_;
    JointMotion& joint_motion_;
    IJointStateProvider& joints_;
    IFrameProvider& frames_;
    const TaskConfig& config_;
    bool box_move_tool_axis_{true};
    robot_msgs::tool_axis::ToolAxis tool_axis_{robot_msgs::tool_axis::ToolAxis::PlusZ};
    rclcpp::Logger logger_;
};