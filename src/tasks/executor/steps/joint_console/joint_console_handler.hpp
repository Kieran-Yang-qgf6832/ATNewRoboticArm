/**
 * @file joint_console_handler.hpp
 * @brief joint_console 步骤：交互式关节运动
 */

#pragma once

#include <functional>
#include <memory>
#include <string>

#include "io/console_input.hpp"
#include "joint_console_motion.hpp"
#include "step_defaults.hpp"
#include "step_fields.hpp"
#include "step_handler.hpp"

class JointConsoleHandler : public StepHandler {
public:
    /// 创建 Qt 输入源；参数为步骤的默认执行时间
    using UiFactory = std::function<std::unique_ptr<IConsoleInput>(double default_duration)>;

    JointConsoleHandler(JointConsoleMotion& motion, std::unique_ptr<IConsoleInput> terminal_input,
                        UiFactory ui_factory, std::function<void()> mark_ui_used);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    JointConsoleMotion& motion_;
    std::unique_ptr<IConsoleInput> terminal_input_;
    UiFactory ui_factory_;
    std::function<void()> mark_ui_used_;
    std::unique_ptr<IConsoleInput> ui_input_;
};