#include "steps/joint_console/joint_console_handler.hpp"

#include <utility>

JointConsoleHandler::JointConsoleHandler(JointConsoleMotion& motion, IConsoleInputFactory& input_factory,
                                         std::function<void()> mark_ui_used)
    : motion_(motion)
    , input_factory_(input_factory)
    , mark_ui_used_(std::move(mark_ui_used)) {}

const StepDescriptor& JointConsoleHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "joint_console", true, false, "joint_traj", 0.05, {"duration", "tolerance", "ui"}};
    return kDescriptor;
}

bool JointConsoleHandler::validate(Step* step, std::string* error) const {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (step == nullptr) {
        return fail("internal error: null step");
    }
    const StepFieldUsage usage(*step);
    if (usage.to || usage.target || usage.offset || usage.action || usage.mode || usage.timeout
        || usage.orientation || usage.frame
        || usage.tool_offset || usage.waypoints) {
        return fail("joint_console accepts only 'duration' (the default motion time) and 'tolerance'");
    }
    if (step->duration < 0.0) {
        return fail("joint_console 'duration' must be non-negative");
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kJointTolerance;
    }
    return true;
}

StepResult JointConsoleHandler::run(const Step& step) {
    if (!step.ui) {
        // 延迟创建 stdin 读线程：没有 joint_console 步骤的序列不应因为 getline 线程
        // 持有 iostream 锁而在进程退出阶段卡住。
        if (!terminal_input_) {
            terminal_input_ = input_factory_.create_terminal();
        }
        if (!terminal_input_) {
            return StepResult::failure("joint_console: terminal input is unavailable");
        }
        return motion_.run(step, *terminal_input_);
    }

    if (mark_ui_used_) {
        mark_ui_used_();
    }
    const double default_duration = step.duration > 0.0 ? step.duration : motion_.config().default_duration;
    if (!ui_input_) {
        ConsoleUiOptions options;
        options.joint_names  = motion_.config().joint_names;
        options.joint_min    = motion_.config().joint_min;
        options.joint_max    = motion_.config().joint_max;
        options.max_step_rad = motion_.config().max_step_rad;
        ui_input_            = input_factory_.create_ui(options, default_duration);
    }
    if (!ui_input_) {
        return StepResult::failure("joint_console: Qt UI unavailable");
    }
    if (!ui_input_->available()) {
        return StepResult::failure("joint_console: Qt UI unavailable: " + ui_input_->error());
    }
    return motion_.run(step, *ui_input_);
}