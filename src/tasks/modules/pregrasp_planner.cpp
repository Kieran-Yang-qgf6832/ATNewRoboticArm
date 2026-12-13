#include "modules/pregrasp_planner.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/logging.hpp>
#include <robot_msgs/srv/solve_ik.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include "modules/motion_common.hpp"
#include "modules/motion_math.hpp"

namespace {

bool finite_vector(const std::vector<double>& values) {
    return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

std::string describe_error(const IkResponse& response) {
    return "code=" + std::to_string(response.error_code) + " message=" + response.message;
}

} // namespace

PregraspPlanner::PregraspPlanner(IIkClient& ik, ITaskClock& clock, rclcpp::Logger logger)
    : ik_(ik)
    , clock_(clock)
    , logger_(logger) {}

PregraspResult PregraspPlanner::plan(const BoxGoal& box_goal, const std::vector<double>& current_joints,
                                     const std::vector<double>& current_position,
                                     const std::vector<double>& current_quaternion, bool constrain_tool_axis,
                                     const PregraspConfig& config) {
    PregraspResult result;
    const auto fail = [&result](const std::string& message) {
        result.success = false;
        result.message = message;
        return result;
    };

    if (box_goal.position.size() != 3 || box_goal.normal.size() != 3 || current_position.size() != 3) {
        return fail("pregrasp planner: box goal/current position must be 3-dimensional");
    }
    if (current_joints.empty() || !finite_vector(current_joints) || !finite_vector(box_goal.position)
        || !finite_vector(box_goal.normal) || !finite_vector(current_position)) {
        return fail("pregrasp planner: current joints/goal contain non-finite values");
    }
    if (!(config.distance > 0.0) || !(config.search_radius >= 0.0) || !(config.search_step > 0.0)
        || !(config.search_budget_s > 0.0)) {
        return fail("pregrasp planner: invalid distance/search_radius/search_step/search_budget");
    }

    const std::vector<double> orientation =
        constrain_tool_axis ? box_goal.orientation : current_quaternion;
    if (orientation.size() != 4 || !finite_vector(orientation)) {
        return fail(
            constrain_tool_axis ? "pregrasp planner: box goal has no valid tool-axis orientation"
                                : "pregrasp planner: current end-effector quaternion is invalid");
    }
    const tf2::Quaternion q_target(orientation[0], orientation[1], orientation[2], orientation[3]);
    if (!(q_target.length2() > 1e-12)) {
        return fail("pregrasp planner: target orientation is degenerate");
    }
    const std::vector<double> target_rotation = motion_math::quaternion_to_rotation_vector(q_target);

    const tf2::Vector3 normal(box_goal.normal[0], box_goal.normal[1], box_goal.normal[2]);
    if (normal.length() < 1e-9) {
        return fail("pregrasp planner: box goal normal is degenerate");
    }
    const tf2::Vector3 unit_normal = normal.normalized();
    const tf2::Vector3 goal_position(box_goal.position[0], box_goal.position[1], box_goal.position[2]);
    const tf2::Vector3 preferred = goal_position + unit_normal * config.distance;

    const tf2::Quaternion q_face(box_goal.face_quaternion.empty() ? 1.0 : box_goal.face_quaternion[0],
                                 box_goal.face_quaternion.size() > 1 ? box_goal.face_quaternion[1] : 0.0,
                                 box_goal.face_quaternion.size() > 2 ? box_goal.face_quaternion[2] : 0.0,
                                 box_goal.face_quaternion.size() > 3 ? box_goal.face_quaternion[3] : 1.0);
    const tf2::Matrix3x3 face_rotation(q_face.normalized());
    const tf2::Vector3 tangent_x = face_rotation * tf2::Vector3(1.0, 0.0, 0.0);
    const tf2::Vector3 tangent_y = face_rotation * tf2::Vector3(0.0, 1.0, 0.0);

    struct Direction {
        tf2::Vector3 vector;
        std::string label;
    };
    std::vector<Direction> directions;
    const tf2::Vector3 current_delta =
        tf2::Vector3(current_position[0], current_position[1], current_position[2]) - preferred;
    if (current_delta.length() > 1e-9) {
        const tf2::Vector3 direction = current_delta.normalized();
        if (direction.dot(unit_normal) >= -1e-9) {
            directions.push_back({direction, "current"});
        }
    }
    const int direction_count = std::max(0, config.direction_count);
    const double tilt        = motion_math::kPi / 4.0;
    for (int i = 0; i < direction_count; ++i) {
        const double azimuth = 2.0 * motion_math::kPi * static_cast<double>(i) / static_cast<double>(direction_count);
        const tf2::Vector3 side =
            tangent_x * std::cos(azimuth) + tangent_y * std::sin(azimuth);
        tf2::Vector3 direction = unit_normal * std::cos(tilt) + side * std::sin(tilt);
        if (direction.length() < 1e-9) {
            continue;
        }
        direction.normalize();
        const int degrees = static_cast<int>(std::lround(azimuth * 180.0 / motion_math::kPi));
        directions.push_back({direction, "dir_" + std::to_string(degrees)});
    }

    const double start_time = clock_.monotonic_seconds();
    int attempts            = 0;
    std::string last_error  = "no IK attempt was made";
    bool budget_exceeded    = false;
    bool interrupted        = false;

    const auto try_candidate = [&](const tf2::Vector3& position, const std::string& label,
                                   double offset_distance) -> bool {
        if (!clock_.ros_ok()) {
            interrupted = true;
            return false;
        }
        if (clock_.monotonic_seconds() - start_time > config.search_budget_s) {
            budget_exceeded = true;
            return false;
        }

        IkRequest request;
        request.mode = constrain_tool_axis ? robot_msgs::srv::SolveIK::Request::MODE_POSITION_TOOL_AXIS
                                           : robot_msgs::srv::SolveIK::Request::MODE_FULL_6DOF;
        request.pose = {
            position.x(), position.y(), position.z(),
            target_rotation[0], target_rotation[1], target_rotation[2],
        };
        request.seed = current_joints;

        const IkResponse response = ik_.solve(request);
        ++attempts;
        if (response.success) {
            result.success         = true;
            result.joints          = response.joints;
            result.position        = {position.x(), position.y(), position.z()};
            result.direction       = label;
            result.offset_distance = offset_distance;
            result.attempts        = attempts;
            result.message         = "IK hit at " + label + " +" + format_number(offset_distance, 3)
                                     + " m from preferred; " + response.message;
            return true;
        }
        last_error = describe_error(response);
        return false;
    };

    if (try_candidate(preferred, "preferred", 0.0)) {
        RCLCPP_INFO(logger_, "box_pregrasp: %s", result.message.c_str());
        return result;
    }

    const int max_steps = std::max(0, static_cast<int>(std::floor(config.search_radius / config.search_step + 1e-9)));
    for (const Direction& direction : directions) {
        for (int step = 1; step <= max_steps; ++step) {
            const double distance = static_cast<double>(step) * config.search_step;
            const tf2::Vector3 candidate = preferred + direction.vector * distance;
            if (try_candidate(candidate, direction.label, distance)) {
                RCLCPP_INFO(logger_, "box_pregrasp: %s", result.message.c_str());
                return result;
            }
            if (budget_exceeded || interrupted) {
                break;
            }
        }
        if (budget_exceeded || interrupted) {
            break;
        }
    }

    result.attempts = attempts;
    if (interrupted) {
        return fail("pregrasp search was interrupted after " + std::to_string(attempts) + " IK attempt(s)");
    }
    if (budget_exceeded) {
        return fail(
            "pregrasp search exceeded the " + format_number(config.search_budget_s, 2) + " s budget after "
            + std::to_string(attempts) + " IK attempt(s); last error: " + last_error);
    }
    return fail(
        "pregrasp search exhausted " + std::to_string(attempts) + " IK attempt(s) within "
        + format_number(config.search_radius, 2) + " m; last error: " + last_error);
}