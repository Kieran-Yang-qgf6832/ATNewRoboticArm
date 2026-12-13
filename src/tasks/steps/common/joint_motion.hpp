/**
 * @file joint_motion.hpp
 * @brief 关节空间运动组件（joint_move / joint_waypoints）
 */

#pragma once

#include <rclcpp/logger.hpp>

#include "steps/common/clock.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

class JointMotion {
public:
    JointMotion(IJointStateProvider& joints, ITrajectorySink& trajectory, StateWaiter& states, ITaskClock& clock,
                rclcpp::Logger logger);

    StepResult run_joint_move(const Step& step);

    StepResult run_joint_waypoints(const Step& step);

    /// 确保控制器处于 joint_traj（joint_console 的 stop 恢复也复用它）
    StepResult ensure_joint_traj();

private:
    IJointStateProvider& joints_;
    ITrajectorySink& trajectory_;
    StateWaiter& states_;
    ITaskClock& clock_;
    rclcpp::Logger logger_;
};