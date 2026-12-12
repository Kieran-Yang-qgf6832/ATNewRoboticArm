#include "steps/joint_move/joint_move_handler.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "motion_common.hpp"
#include "step_defaults.hpp"
#include "step_fields.hpp"

JointMoveHandler::JointMoveHandler(JointMotion& motion, const TaskConfig& config)
    : motion_(motion)
    , config_(config) {}

const StepDescriptor& JointMoveHandler::descriptor() const {
    static const StepDescriptor kDescriptor{true, "joint_move", false, true, "joint_traj"};
    return kDescriptor;
}

bool JointMoveHandler::validate(Step* step, std::string* error) const {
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
    if (usage.offset || usage.action || usage.orientation || usage.frame || usage.tool_offset || usage.ui
        || usage.waypoints) {
        return fail("joint_move accepts only 'to' or 'target'");
    }
    if (usage.to) {
        const auto point = config_.points.find(step->to);
        if (point == config_.points.end()) {
            std::vector<std::string> names;
            names.reserve(config_.points.size());
            for (const auto& entry : config_.points) {
                names.push_back(entry.first);
            }
            return fail("references unknown point '" + step->to + "'; known points: " + join_strings(names));
        }
        step->target = point->second;
    }
    if (!usage.to && !usage.target) {
        return fail("joint_move requires either 'to' (a point name) or 'target' (joint values)");
    }
    if (step->target.size() != config_.joint_count) {
        return fail("joint_move needs " + std::to_string(config_.joint_count) + " joint values, got "
                    + std::to_string(step->target.size()));
    }
    for (const double value : step->target) {
        if (!std::isfinite(value)) {
            return fail("joint_move target contains a non-finite value");
        }
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kJointTolerance;
    }
    return true;
}

StepResult JointMoveHandler::run(const Step& step) {
    return motion_.run_joint_move(step);
}