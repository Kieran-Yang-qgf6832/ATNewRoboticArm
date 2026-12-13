#include "steps/idel/idel_handler.hpp"

#include <string>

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
            *error = "idel accepts no fields other than 'duration' and 'tolerance'";
        }
        return true;
    }
    return false;
}

} // namespace

IdelHandler::IdelHandler(IControllerStateClient& state, ITaskClock& clock, IdelHandlerConfig config)
    : state_(state)
    , clock_(clock)
    , config_(config) {}

const StepDescriptor& IdelHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "idel", false, false, "idel", 0.0, {"duration", "tolerance"}};
    return kDescriptor;
}

bool IdelHandler::validate(Step* step, std::string* error) const {
    if (step == nullptr) {
        if (error != nullptr) {
            *error = "internal error: null step";
        }
        return false;
    }
    return !reject_extra_fields(*step, error);
}

StepResult IdelHandler::run(const Step& step) {
    (void)step;

    if (!state_.set_exp_state("idel")) {
        return StepResult::failure("failed to switch arm_controller to idel");
    }

    clock_.sleep_with_spin(config_.state_settle);

    const double deadline = clock_.monotonic_seconds() + config_.step_timeout;
    std::string state;
    while (clock_.ros_ok()) {
        state_.spin_some();
        state = state_.controller_state(0.5);
        if (state == "idel") {
            clock_.sleep_with_spin(config_.idel_hold);
            return StepResult::success();
        }
        if (clock_.monotonic_seconds() >= deadline) {
            return StepResult::failure(
                "idel did not reach 'idel' within " + std::to_string(config_.step_timeout) + " s (current state: "
                + (state.empty() ? "<unknown>" : state) + ")");
        }
        clock_.sleep_with_spin(0.05);
    }

    return StepResult::failure("idel was interrupted");
}