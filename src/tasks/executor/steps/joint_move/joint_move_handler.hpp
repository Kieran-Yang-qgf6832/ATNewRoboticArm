/**
 * @file joint_move_handler.hpp
 * @brief joint_move 步骤
 */

#pragma once

#include "config/task_config.hpp"
#include "joint_motion.hpp"
#include "step_handler.hpp"

class JointMoveHandler : public StepHandler {
public:
    JointMoveHandler(JointMotion& motion, const TaskConfig& config);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    JointMotion& motion_;
    const TaskConfig& config_;
};