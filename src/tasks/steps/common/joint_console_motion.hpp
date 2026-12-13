/**
 * @file joint_console_motion.hpp
 * @brief joint_console 的执行组件：输入解析、限位校验、轨迹下发与 stop 处理
 */

#pragma once

#include <string>
#include <vector>

#include <rclcpp/logger.hpp>

#include "steps/common/clock.hpp"
#include "ui/joint_console/console_input.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

struct JointConsoleConfig {
    std::vector<std::string> joint_names;
    std::vector<double> joint_min;
    std::vector<double> joint_max;
    double max_step_rad{0.0};
    double default_duration{3.0};
    double state_settle{0.6};
    double settle_duration{0.3};
};

class JointConsoleMotion {
public:
    JointConsoleMotion(IControllerStateClient& state, IJointStateProvider& joints, ITrajectorySink& trajectory,
                       StateWaiter& states, ITaskClock& clock, JointConsoleConfig config, rclcpp::Logger logger);

    StepResult run(const Step& step, IConsoleInput& input);

    const JointConsoleConfig& config() const { return config_; }

private:
    StepResult ensure_joint_traj();

    IControllerStateClient& state_;
    IJointStateProvider& joints_;
    ITrajectorySink& trajectory_;
    StateWaiter& states_;
    ITaskClock& clock_;
    JointConsoleConfig config_;
    rclcpp::Logger logger_;
};