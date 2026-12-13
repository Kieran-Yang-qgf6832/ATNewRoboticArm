#include "steps/wait/wait_handler.hpp"

namespace {

bool reject_extra_fields(const Step& step, std::string* error) {
    const bool uses_target      = !step.target.empty();
    const bool uses_waypoints   = !step.waypoints.empty();
    const bool uses_to          = !step.to.empty();
    const bool uses_offset      = !step.offset.empty();
    const bool uses_action      = !step.action.empty();
    const bool uses_orientation = !step.orientation.empty();
    const bool uses_frame       = !step.frame.empty();
    const bool uses_tool_offset = step.has_tool_offset;
    if (uses_target || uses_waypoints || uses_to || uses_offset || uses_action || uses_orientation || uses_frame
        || uses_tool_offset || step.ui || !step.position.empty() || step.max_drift_deg > 0.0) {
        if (error != nullptr) {
            *error = "wait accepts no fields other than 'duration' and 'tolerance'";
        }
        return true;
    }
    return false;
}

} // namespace

WaitHandler::WaitHandler(ITaskClock& clock)
    : clock_(clock) {}

const StepDescriptor& WaitHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "wait", false, true, nullptr, 0.0, {"duration", "tolerance"}};
    return kDescriptor;
}

bool WaitHandler::validate(Step* step, std::string* error) const {
    if (step == nullptr) {
        if (error != nullptr) {
            *error = "internal error: null step";
        }
        return false;
    }
    return !reject_extra_fields(*step, error);
}

StepResult WaitHandler::run(const Step& step) {
    clock_.sleep_with_spin(step.duration);
    return StepResult::success();
}