/**
 * @file wait_handler.hpp
 * @brief wait 步骤：不切换控制器状态，纯等待
 */

#pragma once

#include "steps/common/clock.hpp"
#include "task_manager/step_handler.hpp"

class WaitHandler : public StepHandler {
public:
    explicit WaitHandler(ITaskClock& clock);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    ITaskClock& clock_;
};