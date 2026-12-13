#include "modules/verify/motion_verifier.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>
#include <vector>

#include "modules/motion_math.hpp"

double MotionVerifier::max_joint_error(const std::vector<double>& target, const std::vector<double>& actual,
                                       std::size_t* worst_index) {
    if (target.size() != actual.size()) {
        return std::numeric_limits<double>::infinity();
    }
    double worst = 0.0;
    std::size_t index = 0;
    for (std::size_t i = 0; i < target.size(); ++i) {
        const double error = std::abs(target[i] - actual[i]);
        if (error >= worst) {
            worst = error;
            index = i;
        }
    }
    if (worst_index != nullptr) {
        *worst_index = index;
    }
    return worst;
}

double MotionVerifier::position_error(const std::vector<double>& target, const std::vector<double>& actual) {
    if (target.size() < 3 || actual.size() < 3) {
        return std::numeric_limits<double>::infinity();
    }
    const double dx = target[0] - actual[0];
    const double dy = target[1] - actual[1];
    const double dz = target[2] - actual[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

double MotionVerifier::max_axis_position_error(const std::vector<double>& target,
                                               const std::vector<double>& actual) {
    if (target.size() < 3 || actual.size() < 3) {
        return std::numeric_limits<double>::infinity();
    }
    return std::max({std::abs(target[0] - actual[0]), std::abs(target[1] - actual[1]),
                     std::abs(target[2] - actual[2])});
}

double MotionVerifier::quaternion_angle_deg(const std::vector<double>& from, const std::vector<double>& to) {
    if (from.size() != 4 || to.size() != 4) {
        return std::numeric_limits<double>::infinity();
    }
    return motion_math::quaternion_angle_deg(from, to);
}

bool MotionVerifier::tool_axis_error_deg(const std::vector<double>& target_quaternion,
                                         const std::vector<double>& actual_quaternion, int tool_axis,
                                         double* error_deg) {
    if (target_quaternion.size() != 4 || actual_quaternion.size() != 4 || error_deg == nullptr) {
        return false;
    }
    const auto axis = static_cast<robot_msgs::tool_axis::ToolAxis>(tool_axis);
    tf2::Quaternion q_target(target_quaternion[0], target_quaternion[1], target_quaternion[2],
                             target_quaternion[3]);
    tf2::Quaternion q_actual(actual_quaternion[0], actual_quaternion[1], actual_quaternion[2],
                             actual_quaternion[3]);
    if (!(q_target.length2() > 1e-12) || !(q_actual.length2() > 1e-12)) {
        return false;
    }
    q_target.normalize();
    q_actual.normalize();
    const tf2::Vector3 target_direction = motion_math::tool_axis_from_quaternion(q_target, axis);
    const tf2::Vector3 actual_direction = motion_math::tool_axis_from_quaternion(q_actual, axis);
    const double dot = std::clamp(target_direction.dot(actual_direction), -1.0, 1.0);
    *error_deg = std::acos(dot) / motion_math::kDegToRad;
    return true;
}