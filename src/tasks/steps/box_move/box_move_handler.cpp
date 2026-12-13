#include "steps/box_move/box_move_handler.hpp"

#include <cmath>
#include <string>

#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

BoxMoveHandler::BoxMoveHandler(BoxMotion& motion, const TaskConfig& config)
    : motion_(motion)
    , config_(config) {}

const StepDescriptor& BoxMoveHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "box_move", false, true, "cart_traj", 0.10,
        {"duration", "tolerance", "frame", "tool_offset", "offset"}};
    return kDescriptor;
}

bool BoxMoveHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.action || usage.orientation || usage.position || usage.max_drift
        || usage.ui || usage.waypoints) {
        return fail("box_move accepts only 'duration' / 'tolerance' / 'frame' / 'tool_offset' / 'offset'");
    }
    if (usage.offset) {
        if (step->offset.size() != 3) {
            return fail("box_move needs a 3-element 'offset', got " + std::to_string(step->offset.size()));
        }
        for (const double value : step->offset) {
            if (!std::isfinite(value)) {
                return fail("box_move offset contains a non-finite value");
            }
        }
    }
    if (step->frame.empty()) {
        step->frame = config_.box_move.frame;
    }
    if (step->has_tool_offset) {
        if (!std::isfinite(step->tool_offset) || step->tool_offset < 0.0) {
            return fail("box_move 'tool_offset' must be a finite non-negative number");
        }
    } else {
        step->tool_offset = config_.box_move.tool_offset;
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kBoxTolerance;
    }
    return true;
}

StepResult BoxMoveHandler::run(const Step& step) {
    return motion_.run_box_move(step);
}