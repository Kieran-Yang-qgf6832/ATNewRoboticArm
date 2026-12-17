#include "steps/joint_waypoints/joint_waypoints_handler.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

JointWaypointsHandler::JointWaypointsHandler(JointMotion& motion, const TaskConfig& config)
    : motion_(motion)
    , config_(config) {}

const StepDescriptor& JointWaypointsHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "joint_waypoints", false, false, "joint_traj", 0.05, {"duration", "tolerance", "waypoints"}};
    return kDescriptor;
}

bool JointWaypointsHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.offset || usage.action || usage.mode || usage.timeout
        || usage.orientation || usage.frame
        || usage.tool_offset || usage.ui || usage.position || usage.max_drift) {
        return fail("joint_waypoints accepts only 'waypoints', 'duration' and 'tolerance'");
    }
    if (step->waypoints.empty()) {
        return fail("joint_waypoints requires a non-empty 'waypoints' list (1.."
                    + std::to_string(step_defaults::kMaxWaypoints) + " waypoints), got 0");
    }
    if (step->waypoints.size() > step_defaults::kMaxWaypoints) {
        return fail("joint_waypoints accepts 1.." + std::to_string(step_defaults::kMaxWaypoints) + " waypoints, got "
                    + std::to_string(step->waypoints.size()));
    }
    for (std::size_t i = 0; i < step->waypoints.size(); ++i) {
        const std::vector<double>& point = step->waypoints[i];
        if (point.size() != config_.joint_count) {
            return fail("joint_waypoints waypoint #" + std::to_string(i) + " needs "
                        + std::to_string(config_.joint_count) + " joint values, got " + std::to_string(point.size()));
        }
        for (std::size_t j = 0; j < point.size(); ++j) {
            if (!std::isfinite(point[j])) {
                return fail("joint_waypoints waypoint #" + std::to_string(i) + " value #" + std::to_string(j)
                            + " is not finite");
            }
        }
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kJointTolerance;
    }
    return true;
}

StepResult JointWaypointsHandler::run(const Step& step) {
    return motion_.run_joint_waypoints(step);
}