#include "steps/reset/reset_handler.hpp"

#include "task_manager/step_fields.hpp"

ResetHandler::ResetHandler(StateWaiter& states)
    : states_(states) {}

const StepDescriptor& ResetHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "reset", true, false, "reset", 0.0, {"duration", "tolerance"}};
    return kDescriptor;
}

bool ResetHandler::validate(Step* step, std::string* error) const {
    if (step == nullptr) {
        if (error != nullptr) {
            *error = "internal error: null step";
        }
        return false;
    }
    const StepFieldUsage usage(*step);
    if (usage.any()) {
        if (error != nullptr) {
            *error = "reset accepts no fields other than 'duration' and 'tolerance'";
        }
        return false;
    }
    return true;
}

StepResult ResetHandler::run(const Step& step) {
    (void)step;
    const StepResult switched = states_.set_state("reset");
    if (!switched.ok) {
        return switched;
    }
    states_.hold(states_.state_settle());
    return states_.wait_for_idel("reset");
}