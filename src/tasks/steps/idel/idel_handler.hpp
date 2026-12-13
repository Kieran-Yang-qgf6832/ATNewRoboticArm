/**
 * @file idel_handler.hpp
 * @brief idel 步骤：切回 idel 并锁定当前位置
 */

#pragma once

#include "steps/common/clock.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

struct IdelHandlerConfig {
    double state_settle{0.6};
    double idel_hold{0.3};
    double step_timeout{30.0};
};

class IdelHandler : public StepHandler {
public:
    IdelHandler(IControllerStateClient& state, ITaskClock& clock, IdelHandlerConfig config);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    IControllerStateClient& state_;
    ITaskClock& clock_;
    IdelHandlerConfig config_;
};