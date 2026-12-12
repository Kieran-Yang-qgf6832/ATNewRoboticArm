#include "steps/pos_move/pos_move_handler.hpp"

#include <cmath>
#include <string>
#include <vector>

#include "motion_common.hpp"
#include "step_defaults.hpp"
#include "step_fields.hpp"

PosMoveHandler::PosMoveHandler(PositionMotion& motion, const TaskConfig& config)
    : motion_(motion)
    , config_(config) {}

const StepDescriptor& PosMoveHandler::descriptor() const {
    static const StepDescriptor kDescriptor{true, "pos_move", false, true, "cart_traj"};
    return kDescriptor;
}

bool PosMoveHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to && usage.position) {
        return fail("pos_move accepts either 'to' or 'position', not both");
    }
    if (!usage.to && !usage.position) {
        return fail("pos_move requires either 'to' (a position name) or 'position' ([x, y, z])");
    }
    if (usage.offset || usage.target || usage.action || usage.frame || usage.tool_offset || usage.ui
        || usage.waypoints) {
        return fail("pos_move accepts only 'to' / 'position' / 'orientation' / 'max_drift_deg'");
    }
    if (usage.to) {
        const auto point = config_.positions.find(step->to);
        if (point == config_.positions.end()) {
            std::vector<std::string> names;
            names.reserve(config_.positions.size());
            for (const auto& entry : config_.positions) {
                names.push_back(entry.first);
            }
            return fail("references unknown position '" + step->to + "'; known positions: " + join_strings(names));
        }
        step->position = point->second;
    }
    if (step->position.size() != 3) {
        return fail("pos_move needs 3 coordinates, got " + std::to_string(step->position.size()));
    }
    for (const double value : step->position) {
        if (!std::isfinite(value)) {
            return fail("pos_move position contains a non-finite value");
        }
    }
    if (usage.orientation) {
        if (step->orientation.size() != 4) {
            return fail("pos_move 'orientation' needs 4 values [x, y, z, w], got "
                        + std::to_string(step->orientation.size()));
        }
        double norm_squared = 0.0;
        for (const double value : step->orientation) {
            if (!std::isfinite(value)) {
                return fail("pos_move orientation contains a non-finite value");
            }
            norm_squared += value * value;
        }
        if (!(norm_squared > 1e-12)) {
            return fail("pos_move orientation must be a non-zero quaternion");
        }
        const double inverse_norm = 1.0 / std::sqrt(norm_squared);
        for (double& value : step->orientation) {
            value *= inverse_norm;
        }
        if (step->max_drift_deg > 0.0) {
            return fail(
                "pos_move with 'orientation' does not use 'max_drift_deg' (roll about the tool z axis is free)");
        }
    } else if (step->max_drift_deg <= 0.0) {
        step->max_drift_deg = config_.max_drift_deg;
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kCartTolerance;
    }
    return true;
}

StepResult PosMoveHandler::run(const Step& step) {
    return motion_.run_position_move(step);
}