#include "xz_axis2d_task.hpp"

#include <algorithm>
#include <cmath>

#include <rclcpp/rclcpp.hpp>

namespace {

constexpr Eigen::Index kTaskDim = 4;
constexpr Eigen::Index kPositionDim = 2;
constexpr double kTwoPi = 2.0 * 3.14159265358979323846;
constexpr double kEps = 1e-9;

Eigen::Matrix3d skew(const Eigen::Vector3d& v) {
    Eigen::Matrix3d m;
    m << 0.0, -v.z(), v.y(),
         v.z(), 0.0, -v.x(),
         -v.y(), v.x(), 0.0;
    return m;
}

/// 工具 -x 世界方向 n -> [yaw, pitch]。基准 n0=(-1,0,0) 时两者均为 0。
Eigen::Vector2d direction_to_angles(const Eigen::Vector3d& n) {
    const double yaw = std::atan2(n.y(), -n.x());
    const double pitch = std::asin(std::clamp(n.z(), -1.0, 1.0));
    return {yaw, pitch};
}

/// d[yaw,pitch]/dn
Eigen::Matrix<double, 2, 3> angles_jacobian_wrt_direction(const Eigen::Vector3d& n) {
    Eigen::Matrix<double, 2, 3> J;
    const double denom = std::max(n.x() * n.x() + n.y() * n.y(), kEps);
    J(0, 0) = n.y() / denom;
    J(0, 1) = -n.x() / denom;
    J(0, 2) = 0.0;
    J(1, 0) = 0.0;
    J(1, 1) = 0.0;
    J(1, 2) = 1.0 / std::sqrt(denom);
    return J;
}

}  // namespace

XZAxis2DTaskMapping::XZAxis2DTaskMapping() = default;

Eigen::Vector3d XZAxis2DTaskMapping::reference_direction() {
    // URDF 零位形下 link4 的 -x 世界方向实测为 (-1, -2e-6, -7.3e-4)，
    // 取整齐的 (-1,0,0) 作基准。
    return Eigen::Vector3d(-1.0, 0.0, 0.0);
}

bool XZAxis2DTaskMapping::position_map(const Eigen::VectorXd& /*joint_pos*/,
                                       const Eigen::Isometry3d& pose,
                                       Eigen::VectorXd* task_position) {
    if (task_position == nullptr || task_position->size() != kTaskDim) {
        return false;
    }

    (*task_position)(0) = pose.translation().x();
    (*task_position)(1) = pose.translation().z();

    const Eigen::Vector3d n = -(pose.linear().col(0));  // link4 -x 世界方向
    if (!n.allFinite() || n.norm() < kEps) {
        direction_valid_ = false;
        return false;
    }
    const Eigen::Vector3d unit = n.normalized();
    cached_n_        = unit;
    direction_valid_ = true;

    const Eigen::Vector2d angles = direction_to_angles(unit);
    (*task_position)(2) = angles.x();
    (*task_position)(3) = angles.y();
    return task_position->allFinite();
}

bool XZAxis2DTaskMapping::jacobian_map(const Eigen::VectorXd& /*joint_pos*/,
                                       const Eigen::VectorXd& /*error*/,
                                       const Eigen::MatrixXd& jacobian,
                                       Eigen::MatrixXd* task_jacobian) {
    if (task_jacobian == nullptr || jacobian.rows() != 6 || jacobian.cols() < kTaskDim) {
        return false;
    }
    if (task_jacobian->rows() != kTaskDim || task_jacobian->cols() != jacobian.cols()) {
        return false;
    }
    if (!direction_valid_) {
        return false;
    }

    // 位置行：GN 雅可比 = +J_v 的 x/z 行。
    task_jacobian->row(0) = jacobian.row(0);
    task_jacobian->row(1) = jacobian.row(2);

    // 指向行：ω = J_w·dq，dn/dq = -skew(n)·J_w，
    // J_[yaw,pitch] = (d[yaw,pitch]/dn) · dn/dq。
    const Eigen::Matrix<double, 2, 3> dangles_dn = angles_jacobian_wrt_direction(cached_n_);
    const Eigen::MatrixXd dn_dq = -skew(cached_n_) * jacobian.bottomRows<3>();
    task_jacobian->block(2, 0, 2, jacobian.cols()) = dangles_dn * dn_dq;

    return task_jacobian->allFinite();
}

bool XZAxis2DTaskMapping::error_map(const Eigen::VectorXd& target,
                                    const Eigen::VectorXd& current,
                                    Eigen::VectorXd* error) {
    if (error == nullptr || target.size() != kTaskDim || current.size() != kTaskDim || error->size() != kTaskDim) {
        return false;
    }

    error->head<kPositionDim>() = target.head<kPositionDim>() - current.head<kPositionDim>();
    (*error)(2) = std::remainder(target(2) - current(2), kTwoPi);
    (*error)(3) = std::remainder(target(3) - current(3), kTwoPi);
    return error->allFinite();
}

bool XZAxis2DTaskMapping::target_from_pose(const Eigen::VectorXd& /*joint_pos*/,
                                           const Eigen::VectorXd& pose,
                                           Eigen::VectorXd* target) const {
    if (target == nullptr || target->size() != kTaskDim || pose.size() != 6) {
        return false;
    }

    if (std::abs(pose(1)) > 1e-6) {
        RCLCPP_WARN(rclcpp::get_logger("XZAxis2DTaskMapping"),
                    "目标 y=%.4f 被忽略：4dof xz_axis2d 映射让出了 y 自由度", pose(1));
    }

    (*target)(0) = pose(0);
    (*target)(1) = pose(2);

    const Eigen::Vector3d rv = pose.segment<3>(3);
    const double angle = rv.norm();
    Eigen::Matrix3d R = Eigen::Matrix3d::Identity();
    if (angle > kEps) {
        R = Eigen::AngleAxisd(angle, rv / angle).toRotationMatrix();
    }
    const Eigen::Vector3d n = (R * reference_direction()).normalized();
    const Eigen::Vector2d angles = direction_to_angles(n);
    (*target)(2) = angles.x();
    (*target)(3) = angles.y();
    return target->allFinite();
}
