/**
 * @file teach_handler.hpp
 * @brief teach 步骤：进入示教状态并按时长守候
 */

#pragma once

#include "task_manager/step_handler.hpp"
#include "steps/common/timed_state_motion.hpp"

class TeachHandler : public StepHandler {
public:
    explicit TeachHandler(TimedStateMotion& motion);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    TimedStateMotion& motion_;
};