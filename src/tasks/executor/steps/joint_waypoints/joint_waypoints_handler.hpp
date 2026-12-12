/**
 * @file joint_waypoints_handler.hpp
 * @brief joint_waypoints 步骤
 */

#pragma once

#include "config/task_config.hpp"
#include "joint_motion.hpp"
#include "step_handler.hpp"

class JointWaypointsHandler : public StepHandler {
public:
    JointWaypointsHandler(JointMotion& motion, const TaskConfig& config);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    JointMotion& motion_;
    const TaskConfig& config_;
};