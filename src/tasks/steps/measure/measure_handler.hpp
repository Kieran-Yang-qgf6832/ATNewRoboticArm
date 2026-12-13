/**
 * @file measure_handler.hpp
 * @brief measure 步骤：进入参数辨识状态并按时长守候
 */

#pragma once

#include "task_manager/step_handler.hpp"
#include "steps/common/timed_state_motion.hpp"

class MeasureHandler : public StepHandler {
public:
    explicit MeasureHandler(TimedStateMotion& motion);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    TimedStateMotion& motion_;
};