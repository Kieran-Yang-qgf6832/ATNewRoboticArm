/**
 * @file task_space_move_handler.hpp
 * @brief cart_move / admittance_move 共用的任务空间位移 handler
 */

#pragma once

#include <string>

#include "steps/common/cart_motion.hpp"
#include "task_manager/step_handler.hpp"

class TaskSpaceMoveHandler : public StepHandler {
public:
    TaskSpaceMoveHandler(std::string type, std::string state_name, CartMotion& motion);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    StepDescriptor descriptor_;
    std::string state_name_;
    CartMotion& motion_;
};