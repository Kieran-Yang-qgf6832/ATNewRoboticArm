/**
 * @file joint_console_handler.hpp
 * @brief joint_console 步骤：交互式关节运动
 */

#pragma once

#include <functional>
#include <memory>
#include <string>

#include "ui/joint_console/console_input.hpp"
#include "ui/joint_console/console_input_factory.hpp"
#include "steps/common/joint_console_motion.hpp"
#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"
#include "task_manager/step_handler.hpp"

class JointConsoleHandler : public StepHandler {
public:
    JointConsoleHandler(JointConsoleMotion& motion, IConsoleInputFactory& input_factory,
                        std::function<void()> mark_ui_used);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    JointConsoleMotion& motion_;
    IConsoleInputFactory& input_factory_;
    std::unique_ptr<IConsoleInput> terminal_input_;
    std::unique_ptr<IConsoleInput> ui_input_;
    std::function<void()> mark_ui_used_;
};