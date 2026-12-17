#include "steps/cart_move/task_space_move_handler.hpp"

#include <cmath>
#include <string>
#include <utility>

#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

TaskSpaceMoveHandler::TaskSpaceMoveHandler(std::string type, std::string state_name, CartMotion& motion)
    : descriptor_{true, std::move(type), false, true, "cart_traj", 0.02, {"duration", "tolerance", "offset"}}
    , state_name_(std::move(state_name))
    , motion_(motion) {}

const StepDescriptor& TaskSpaceMoveHandler::descriptor() const {
    return descriptor_;
}

bool TaskSpaceMoveHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.action || usage.mode || usage.timeout || usage.orientation
        || usage.frame || usage.tool_offset || usage.ui
        || usage.waypoints) {
        return fail(descriptor_.type + " accepts only 'offset'");
    }
    if (!usage.offset) {
        return fail(descriptor_.type + " requires an 'offset' (relative end-effector displacement)");
    }
    if (step->offset.size() != 3) {
        return fail(descriptor_.type + " needs a 3-element 'offset', got " + std::to_string(step->offset.size()));
    }
    for (const double value : step->offset) {
        if (!std::isfinite(value)) {
            return fail(descriptor_.type + " offset contains a non-finite value");
        }
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kCartTolerance;
    }
    return true;
}

StepResult TaskSpaceMoveHandler::run(const Step& step) {
    return motion_.run_task_space_move(step, state_name_);
}