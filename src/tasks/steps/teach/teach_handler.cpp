#include "steps/teach/teach_handler.hpp"

#include "task_manager/step_fields.hpp"

TeachHandler::TeachHandler(TimedStateMotion& motion)
    : motion_(motion) {}

const StepDescriptor& TeachHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "teach", true, true, "teach_pendant", 0.0, {"duration", "tolerance"}};
    return kDescriptor;
}

bool TeachHandler::validate(Step* step, std::string* error) const {
    if (step == nullptr) {
        if (error != nullptr) {
            *error = "internal error: null step";
        }
        return false;
    }
    const StepFieldUsage usage(*step);
    if (usage.any()) {
        if (error != nullptr) {
            *error = "teach accepts no fields other than 'duration' and 'tolerance'";
        }
        return false;
    }
    return true;
}

StepResult TeachHandler::run(const Step& step) {
    return motion_.run_timed_state(step, "teach_pendant");
}