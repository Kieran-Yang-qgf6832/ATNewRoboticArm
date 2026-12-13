#include "steps/measure/measure_handler.hpp"

#include "task_manager/step_fields.hpp"

MeasureHandler::MeasureHandler(TimedStateMotion& motion)
    : motion_(motion) {}

const StepDescriptor& MeasureHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "measure", true, true, "measure", 0.0, {"duration", "tolerance"}};
    return kDescriptor;
}

bool MeasureHandler::validate(Step* step, std::string* error) const {
    if (step == nullptr) {
        if (error != nullptr) {
            *error = "internal error: null step";
        }
        return false;
    }
    const StepFieldUsage usage(*step);
    if (usage.any()) {
        if (error != nullptr) {
            *error = "measure accepts no fields other than 'duration' and 'tolerance'";
        }
        return false;
    }
    return true;
}

StepResult MeasureHandler::run(const Step& step) {
    return motion_.run_timed_state(step, "measure");
}