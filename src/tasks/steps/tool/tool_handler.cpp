#include "steps/tool/tool_handler.hpp"

#include <rclcpp/logging.hpp>

ToolHandler::ToolHandler(IToolSink& sink, const ToolConfig& config, rclcpp::Logger logger)
    : sink_(sink)
    , config_(config)
    , logger_(logger) {}

const StepDescriptor& ToolHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "tool", false, false, nullptr, 0.0, {"duration", "tolerance", "action"}};
    return kDescriptor;
}

bool ToolHandler::action_is_on(const std::string& action) const {
    return action == config_.on || action == "on";
}

bool ToolHandler::action_is_off(const std::string& action) const {
    return action == config_.off || action == "off";
}

bool ToolHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.offset || usage.mode || usage.timeout || usage.orientation
        || usage.frame || usage.tool_offset || usage.ui
        || usage.waypoints) {
        return fail("tool accepts only 'action'");
    }
    if (!usage.action) {
        return fail("tool requires an 'action'");
    }
    if (!action_is_on(step->action) && !action_is_off(step->action)) {
        return fail(
            "tool action '" + step->action + "' is neither '" + config_.on + "'/'on' nor '" + config_.off + "'/'off'");
    }
    return true;
}

StepResult ToolHandler::run(const Step& step) {
    const bool on = action_is_on(step.action);
    if (!sink_.publish_tool(on)) {
        return StepResult::failure("tool command publisher is unavailable");
    }
    RCLCPP_INFO(logger_, "tool '%s' -> %s (action '%s')", config_.name.c_str(), on ? "ON" : "OFF", step.action.c_str());
    return StepResult::success();
}