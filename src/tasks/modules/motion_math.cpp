#include "modules/motion_math.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <vector>

#include <tf2/LinearMath/Matrix3x3.h>

namespace motion_math {

tf2::Vector3 local_tool_axis(robot_msgs::tool_axis::ToolAxis axis) {
    const auto v = robot_msgs::tool_axis::unit(axis);
    return tf2::Vector3(v[0], v[1], v[2]);
}

tf2::Vector3 tool_axis_from_quaternion(const tf2::Quaternion& orientation,
                                       robot_msgs::tool_axis::ToolAxis axis) {
    tf2::Vector3 result = tf2::Matrix3x3(orientation) * local_tool_axis(axis);
    result.normalize();
    return result;
}

std::vector<double> quaternion_to_rotation_vector(const tf2::Quaternion& orientation) {
    double x = orientation.x();
    double y = orientation.y();
    double z = orientation.z();
    double w = orientation.w();
    if (w < 0.0) {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }
    w = std::clamp(w, -1.0, 1.0);

    const double half_angle = std::acos(w);
    const double sin_half   = std::sin(half_angle);
    if (std::abs(sin_half) < 1e-12) {
        return {0.0, 0.0, 0.0};
    }
    const double scale = 2.0 * half_angle / sin_half;
    return {scale * x, scale * y, scale * z};
}

tf2::Quaternion quaternion_from_rotation_vector(const std::vector<double>& rotation_vector) {
    if (rotation_vector.size() != 3) {
        return tf2::Quaternion::getIdentity();
    }
    const tf2::Vector3 vector(rotation_vector[0], rotation_vector[1], rotation_vector[2]);
    const double norm = vector.length();
    if (norm < 1e-12) {
        return tf2::Quaternion::getIdentity();
    }
    return tf2::Quaternion(vector / norm, norm);
}

std::vector<double> rotation_vector_near_reference(const std::vector<double>& target,
                                                   const std::vector<double>& reference) {
    if (target.size() != 3 || reference.size() != 3) {
        return target;
    }
    tf2::Vector3 t(target[0], target[1], target[2]);
    const tf2::Vector3 ref(reference[0], reference[1], reference[2]);
    const double norm = t.length();
    if (norm < 1e-9) {
        return target;
    }
    const tf2::Vector3 axis = t / norm;
    tf2::Vector3 best = t;
    double best_distance = (t - ref).length();
    for (const int k : {-1, 1}) {
        const tf2::Vector3 candidate = t + axis * (2.0 * kPi * static_cast<double>(k));
        const double distance = (candidate - ref).length();
        if (distance < best_distance) {
            best = candidate;
            best_distance = distance;
        }
    }
    return {best.x(), best.y(), best.z()};
}

std::vector<double> build_tool_axis_target(const std::vector<double>& start_quaternion,
                                           const std::vector<double>& target_quaternion,
                                           robot_msgs::tool_axis::ToolAxis tool_axis) {
    if (start_quaternion.size() != 4 || target_quaternion.size() != 4) {
        return {};
    }

    tf2::Quaternion q_start(start_quaternion[0], start_quaternion[1], start_quaternion[2], start_quaternion[3]);
    tf2::Quaternion q_given(target_quaternion[0], target_quaternion[1], target_quaternion[2], target_quaternion[3]);
    q_start.normalize();
    q_given.normalize();

    const tf2::Vector3 z_start  = tool_axis_from_quaternion(q_start, tool_axis);
    const tf2::Vector3 z_target = tool_axis_from_quaternion(q_given, tool_axis);

    if (tool_axis == robot_msgs::tool_axis::ToolAxis::MinusX) {
        const tf2::Vector3 base = local_tool_axis(tool_axis);
        const double dot        = std::clamp(base.dot(z_target), -1.0, 1.0);
        const double angle      = std::acos(dot);
        tf2::Quaternion q_target;
        if (angle < kAxisAlignEpsilon) {
            q_target = tf2::Quaternion::getIdentity();
        } else if (kPi - angle < kAxisAlignEpsilon) {
            q_target = tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), kPi);
        } else {
            tf2::Vector3 axis = base.cross(z_target);
            axis.normalize();
            q_target = tf2::Quaternion(axis, angle);
        }
        q_target.normalize();
        return rotation_vector_near_reference(
            quaternion_to_rotation_vector(q_target), quaternion_to_rotation_vector(q_start));
    }

    const double dot   = std::clamp(z_start.dot(z_target), -1.0, 1.0);
    const double angle = std::acos(dot);

    tf2::Quaternion q_target;
    if (angle < kAxisAlignEpsilon) {
        q_target = q_start;
    } else if (kPi - angle < kAxisAlignEpsilon) {
        q_target = q_given;
    } else {
        const tf2::Vector3 local = local_tool_axis(tool_axis);
        const tf2::Vector3 local_ref =
            std::abs(local.x()) < 0.9 ? tf2::Vector3(1.0, 0.0, 0.0) : tf2::Vector3(0.0, 1.0, 0.0);
        tf2::Vector3 local_third = local.cross(local_ref);
        local_third.normalize();

        tf2::Vector3 ref_world  = tf2::Matrix3x3(q_start) * local_ref;
        tf2::Vector3 ref_target = ref_world - z_target * ref_world.dot(z_target);
        if (ref_target.length() < 1e-9) {
            const tf2::Vector3 reference =
                std::abs(z_target.x()) < 0.9 ? tf2::Vector3(1.0, 0.0, 0.0) : tf2::Vector3(0.0, 1.0, 0.0);
            ref_target = reference - z_target * reference.dot(z_target);
        }
        ref_target.normalize();
        tf2::Vector3 third_target = z_target.cross(ref_target);
        third_target.normalize();

        const tf2::Matrix3x3 local_basis(local.x(), local_ref.x(), local_third.x(), local.y(), local_ref.y(),
                                         local_third.y(), local.z(), local_ref.z(), local_third.z());
        const tf2::Matrix3x3 target_basis(z_target.x(), ref_target.x(), third_target.x(), z_target.y(),
                                          ref_target.y(), third_target.y(), z_target.z(), ref_target.z(),
                                          third_target.z());
        (target_basis * local_basis.transpose()).getRotation(q_target);
        q_target.normalize();
    }
    return quaternion_to_rotation_vector(q_target);
}

double quaternion_angle_deg(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != 4 || b.size() != 4) {
        return 0.0;
    }
    const double dot = std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
    return 2.0 * std::acos(std::min(1.0, dot)) / kDegToRad;
}

} // namespace motion_math