#include "base_compensator.hpp"

#include <cmath>

namespace arm_controller {

Eigen::Isometry3d task_pose_to_isometry(const Eigen::VectorXd& pose) {
    Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
    if (pose.size() != 6 || !pose.allFinite()) {
        return out;
    }
    out.translation() = pose.head<3>();
    const Eigen::Vector3d rotation_vector = pose.tail<3>();
    const double angle                    = rotation_vector.norm();
    if (angle > 1e-12) {
        out.linear() = Eigen::AngleAxisd(angle, rotation_vector / angle).toRotationMatrix();
    }
    return out;
}

Eigen::VectorXd isometry_to_task_pose(const Eigen::Isometry3d& pose) {
    Eigen::VectorXd out(6);
    out.setZero();
    if (!pose.matrix().allFinite()) {
        return out;
    }
    out.head<3>() = pose.translation();
    const Eigen::AngleAxisd rotation(pose.linear());
    if (std::abs(rotation.angle()) < 1e-12) {
        out.tail<3>().setZero();
    } else {
        out.tail<3>() = rotation.angle() * rotation.axis();
    }
    return out;
}

bool BaseCompensator::compensate(const Eigen::VectorXd& pose_planned, const Eigen::VectorXd& vel_planned,
                                 const Eigen::VectorXd& acc_planned, const BaseMotionSample& base, Eigen::VectorXd* pose_out,
                                 Eigen::VectorXd* vel_out, Eigen::VectorXd* acc_out) const {
    if (!anchored_ || pose_out == nullptr || vel_out == nullptr || acc_out == nullptr) {
        return false;
    }
    if (pose_planned.size() != 6 || vel_planned.size() != 6 || acc_planned.size() != 6 || pose_out->size() != 6
        || vel_out->size() != 6 || acc_out->size() != 6) {
        return false;
    }
    if (!pose_planned.allFinite() || !vel_planned.allFinite() || !acc_planned.allFinite()) {
        return false;
    }

    const Eigen::Matrix3d rotation_anchor = anchor_.linear();
    const Eigen::Vector3d position_anchor = anchor_.translation();
    const Eigen::Matrix3d rotation_base   = base.orientation.toRotationMatrix();
    const Eigen::Matrix3d rotation_base_t = rotation_base.transpose();
    if (!rotation_base.allFinite() || !base.position.allFinite()) {
        return false;
    }

    // ---- 位姿：先把规划目标冻结到 world，再换算回当前基座系 ----
    const Eigen::Isometry3d planned = task_pose_to_isometry(pose_planned);
    const Eigen::Vector3d position_world   = position_anchor + rotation_anchor * planned.translation();
    const Eigen::Matrix3d rotation_world   = rotation_anchor * planned.linear();
    const Eigen::Vector3d arm_world        = position_world - base.position;

    Eigen::Isometry3d target_base = Eigen::Isometry3d::Identity();
    target_base.translation()     = rotation_base_t * arm_world;
    target_base.linear()          = rotation_base_t * rotation_world;
    *pose_out                     = isometry_to_task_pose(target_base);

    // ---- 速度：ddt(Rᵀ·r) = Rᵀ(ṗ_w − ṗ_b − ω_b×r) ----
    const Eigen::Vector3d velocity_world        = rotation_anchor * vel_planned.head<3>();
    const Eigen::Vector3d angular_velocity_world = rotation_anchor * vel_planned.tail<3>();
    const Eigen::Vector3d base_velocity          = base.linear_velocity;
    const Eigen::Vector3d base_angular_velocity  = base.angular_velocity;
    vel_out->head<3>() =
        rotation_base_t * (velocity_world - base_velocity - base_angular_velocity.cross(arm_world));
    vel_out->tail<3>() = rotation_base_t * (angular_velocity_world - base_angular_velocity);

    // ---- 加速度：相对运动公式（欧拉 + 向心 + 科氏）----
    const Eigen::Vector3d acceleration_world        = rotation_anchor * acc_planned.head<3>();
    const Eigen::Vector3d angular_acceleration_world = rotation_anchor * acc_planned.tail<3>();
    const Eigen::Vector3d base_acceleration          = base.linear_acceleration;
    const Eigen::Vector3d base_angular_acceleration  = base.angular_acceleration;
    const Eigen::Vector3d relative_velocity_world    = velocity_world - base_velocity;

    // 向心项是 **正号**：目标是 world 固定、基座以 ω 匀速旋转时，目标在基座系里的
    // 位置 x_c = Rᵀ·r 会跟着旋转，其二阶导为 +ω×(ω×x_c)。这里容易照抄「旋转系里
    // 的虚拟力公式」把符号写成负的，结果是加速度少了 2ω²r 量级（0.1 rad/s、0.45 m
    // 时约 0.9 mm/s²→ 位置环看不出，但前馈会持续偏）。
    acc_out->head<3>() = rotation_base_t
                         * (acceleration_world - base_acceleration - base_angular_acceleration.cross(arm_world)
                            + base_angular_velocity.cross(base_angular_velocity.cross(arm_world))
                            - 2.0 * base_angular_velocity.cross(relative_velocity_world));
    acc_out->tail<3>() = rotation_base_t
                         * (angular_acceleration_world - base_angular_acceleration
                            - base_angular_velocity.cross(angular_velocity_world - base_angular_velocity));

    return pose_out->allFinite() && vel_out->allFinite() && acc_out->allFinite();
}

}  // namespace arm_controller
