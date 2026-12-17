#include "steps/cart_waypoints/cart_waypoints_handler.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include "modules/motion_common.hpp"
#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

CartWaypointsHandler::CartWaypointsHandler(CartMotion& motion)
    : motion_(motion) {}

const StepDescriptor& CartWaypointsHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "cart_waypoints", false, false, "cart_traj", 0.02, {"duration", "tolerance", "waypoints"}};
    return kDescriptor;
}

bool CartWaypointsHandler::validate(Step* step, std::string* error) const {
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
        return fail("cart_waypoints accepts only 'waypoints', 'duration' and 'tolerance'");
    }
    if (step->waypoints.empty()) {
        return fail("cart_waypoints requires a non-empty 'waypoints' list (1.."
                    + std::to_string(step_defaults::kMaxWaypoints) + " waypoints), got 0");
    }
    if (step->waypoints.size() > step_defaults::kMaxWaypoints) {
        return fail("cart_waypoints accepts 1.." + std::to_string(step_defaults::kMaxWaypoints) + " waypoints, got "
                    + std::to_string(step->waypoints.size()));
    }
    for (std::size_t i = 0; i < step->waypoints.size(); ++i) {
        const std::vector<double>& point = step->waypoints[i];
        if (point.size() != 7) {
            return fail("cart_waypoints waypoint #" + std::to_string(i)
                        + " needs 7 values [x, y, z, qx, qy, qz, qw], got " + std::to_string(point.size()));
        }
        for (std::size_t j = 0; j < point.size(); ++j) {
            if (!std::isfinite(point[j])) {
                return fail("cart_waypoints waypoint #" + std::to_string(i) + " value #" + std::to_string(j)
                            + " is not finite");
            }
        }
        const double norm_squared =
            point[3] * point[3] + point[4] * point[4] + point[5] * point[5] + point[6] * point[6];
        if (!(norm_squared > 1e-12)) {
            return fail("cart_waypoints waypoint #" + std::to_string(i) + " has a degenerate quaternion (norm = "
                        + format_number(std::sqrt(norm_squared), 9) + ")");
        }
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kCartTolerance;
    }
    return true;
}

StepResult CartWaypointsHandler::run(const Step& step) {
    return motion_.run_cart_waypoints(step);
}