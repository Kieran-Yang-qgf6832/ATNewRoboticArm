/**
 * @file reset_handler.hpp
 * @brief reset 步骤：复位并等待控制器回到 idel
 */

#pragma once

#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"

class ResetHandler : public StepHandler {
public:
    explicit ResetHandler(StateWaiter& states);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    StateWaiter& states_;
};