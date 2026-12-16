#include "model_from_urdf.hpp"

#include <pinocchio/parsers/urdf.hpp>

#include <filesystem>
#include <sstream>
#include <stdexcept>


ModelFromURDF::ModelFromURDF(const std::string& file_name, const std::string& end_link_name) {
    std::filesystem::path urdf_file(file_name);
    if (!std::filesystem::is_regular_file(file_name)) {
        throw std::runtime_error("Unable to find the robot URDF at: " + urdf_file.string());
    }

    pinocchio::urdf::buildModel(urdf_file.string(), model_);
    data_ = pinocchio::Data(model_);
    base_motion_data_ = pinocchio::Data(model_);
    payload_data_ = pinocchio::Data(model_);
    payload_jacobian_.resize(6, model_.nv);
    if (!model_.existFrame(end_link_name)) {
        throw std::runtime_error("The URDF model does not contain the end-effector frame: " + std::string(end_link_name));
    }

    end_effector_frame_id_ = model_.getFrameId(end_link_name);
}

int ModelFromURDF::dof() const {
    return model_.nv;
}

Eigen::Isometry3d ModelFromURDF::forward_kinematics(const Eigen::VectorXd& q) const {
    check_vector_dimension(q);
    pinocchio::framesForwardKinematics(model_, data_, q);

    const pinocchio::SE3& end_effector_pose = data_.oMf[end_effector_frame_id_];
    Eigen::Isometry3d pose                  = Eigen::Isometry3d::Identity();
    pose.linear()                           = end_effector_pose.rotation();
    pose.translation()                      = end_effector_pose.translation();
    return pose;
}

bool ModelFromURDF::geometric_jacobian(const Eigen::VectorXd& q, Eigen::MatrixXd* jacobian) const {
    if (jacobian == nullptr) {
        return false;
    }
    check_vector_dimension(q);

    if (jacobian->rows() != 6 || jacobian->cols() != model_.nv) {
        return false;
    }
    pinocchio::computeFrameJacobian(model_, data_, q, end_effector_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, *jacobian);
    return jacobian->allFinite();
}

bool ModelFromURDF::inverse_dynamic(const Eigen::VectorXd& q,
                                    const Eigen::VectorXd& dq,
                                    const Eigen::VectorXd& ddq,
                                    Eigen::VectorXd* joint_torque) {
    if (joint_torque == nullptr) {
        return false;
    }
    check_vector_dimension(q);
    if (dq.size() != model_.nv) {
        std::ostringstream message;
        message << "Invalid velocity size: expected " << model_.nv << ", got " << dq.size();
        throw std::invalid_argument(message.str());
    }
    if (ddq.size() != model_.nv) {
        std::ostringstream message;
        message << "Invalid acceleration size: expected " << model_.nv << ", got " << ddq.size();
        throw std::invalid_argument(message.str());
    }

    if (joint_torque->size() != model_.nv) {
        return false;
    }
    *joint_torque = pinocchio::rnea(model_, data_, q, dq, ddq);
    return joint_torque->allFinite();
}

bool ModelFromURDF::payload_torque(const Eigen::VectorXd& q,
                                   const Eigen::VectorXd& dq,
                                   const Eigen::VectorXd& ddq,
                                   const PayloadParams& payload,
                                   Eigen::VectorXd* joint_torque) {
    if (joint_torque == nullptr) {
        return false;
    }
    check_vector_dimension(q);
    if (dq.size() != model_.nv || ddq.size() != model_.nv || joint_torque->size() != model_.nv) {
        return false;
    }
    if (!payload.valid) {
        joint_torque->setZero();
        return true;
    }

    pinocchio::forwardKinematics(model_, payload_data_, q, dq, ddq);
    pinocchio::computeJointJacobians(model_, payload_data_, q);
    pinocchio::updateFramePlacements(model_, payload_data_);

    const pinocchio::SE3& end_pose = payload_data_.oMf[end_effector_frame_id_];
    const Eigen::Matrix3d rotation   = end_pose.rotation();
    const Eigen::Vector3d arm        = rotation * payload.offset;

    const pinocchio::Motion frame_velocity =
        pinocchio::getFrameVelocity(model_, payload_data_, end_effector_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED);
    const pinocchio::Motion frame_acceleration = pinocchio::getFrameClassicalAcceleration(
        model_, payload_data_, end_effector_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED);
    const Eigen::Vector3d omega = frame_velocity.angular();
    const Eigen::Vector3d alpha = frame_acceleration.angular();
    const Eigen::Vector3d com_acceleration =
        frame_acceleration.linear() + alpha.cross(arm) + omega.cross(omega.cross(arm));

    const Eigen::Vector3d gravity(0.0, 0.0, -9.81);
    const Eigen::Vector3d force = payload.mass * (com_acceleration - gravity);

    const double lx = payload.size.x();
    const double ly = payload.size.y();
    const double lz = payload.size.z();
    const Eigen::Vector3d body_inertia(
        payload.mass / 12.0 * (ly * ly + lz * lz),
        payload.mass / 12.0 * (lx * lx + lz * lz),
        payload.mass / 12.0 * (lx * lx + ly * ly));
    const Eigen::Matrix3d yaw_rotation =
        Eigen::AngleAxisd(payload.yaw, Eigen::Vector3d::UnitZ()).toRotationMatrix();
    const Eigen::Matrix3d load_rotation = rotation * yaw_rotation;
    const Eigen::Matrix3d inertia_world =
        load_rotation * body_inertia.asDiagonal() * load_rotation.transpose();
    const Eigen::Vector3d moment = inertia_world * alpha + omega.cross(inertia_world * omega);

    if (payload_jacobian_.rows() != 6 || payload_jacobian_.cols() != model_.nv) {
        payload_jacobian_.resize(6, model_.nv);
    }
    pinocchio::getFrameJacobian(
        model_, payload_data_, end_effector_frame_id_, pinocchio::LOCAL_WORLD_ALIGNED, payload_jacobian_);

    joint_torque->noalias() =
        payload_jacobian_.topRows(3).transpose() * force
        + payload_jacobian_.bottomRows(3).transpose() * (arm.cross(force) + moment);
    return joint_torque->allFinite();
}

bool ModelFromURDF::base_motion_torque(const Eigen::VectorXd& q,
                                       const Eigen::Vector3d& linear_acceleration,
                                       const Eigen::Vector3d& angular_velocity,
                                       const Eigen::Vector3d& angular_acceleration,
                                       Eigen::VectorXd* joint_torque) {
    if (joint_torque == nullptr) {
        return false;
    }
    check_vector_dimension(q);
    if (joint_torque->size() != model_.nv) {
        return false;
    }
    if (!linear_acceleration.allFinite() || !angular_velocity.allFinite()
        || !angular_acceleration.allFinite()) {
        return false;
    }

    if (joint_jacobian_.cols() != model_.nv) {
        joint_jacobian_.resize(6, model_.nv);
    }

    pinocchio::forwardKinematics(model_, base_motion_data_, q);
    pinocchio::computeJointJacobians(model_, base_motion_data_, q);

    joint_torque->setZero();
    for (pinocchio::JointIndex i = 1; i < static_cast<pinocchio::JointIndex>(model_.njoints); ++i) {
        const pinocchio::Inertia& inertia = model_.inertias[i];
        if (!(inertia.mass() > 0.0)) {
            continue;
        }

        const pinocchio::SE3& placement = base_motion_data_.oMi[i];
        const Eigen::Vector3d joint_position = placement.translation();
        const Eigen::Vector3d com = joint_position + placement.rotation() * inertia.lever();
        const Eigen::Vector3d arm = com - joint_position;

        // 质心的线/角加速度（基座系）：FK 给出的是关节原点的雅可比，质心处要做
        // Jp = Jv - skew(r_com - r_joint)·Jw 的平移修正；为免 3×nv 临时分配，
        // 直接展开成 Jv^T·F + Jw^T(r×F + M)。
        const Eigen::Vector3d a_com = linear_acceleration + angular_acceleration.cross(com)
                                      + angular_velocity.cross(angular_velocity.cross(com));
        const Eigen::Vector3d force = inertia.mass() * a_com;

        const Eigen::Matrix3d inertia_base =
            placement.rotation() * inertia.inertia().matrix() * placement.rotation().transpose();
        const Eigen::Vector3d moment = inertia_base * angular_acceleration
                                       + angular_velocity.cross(inertia_base * angular_velocity);

        // Pinocchio 的 getJointJacobian 只写该关节的**祖先列**，子孙列保持缓冲区旧值；
        // 复用同一 6×nv 缓冲时，joint i 的子孙列会残留 joint i-1 的雅可比，导致后几个
        // 关节的前馈随调用历史漂移（实测 joint3/4 偏大 3–7 倍）。每拍先清零。
        joint_jacobian_.setZero();
        pinocchio::getJointJacobian(model_, base_motion_data_, i, pinocchio::LOCAL_WORLD_ALIGNED, joint_jacobian_);
        joint_torque->noalias() += joint_jacobian_.topRows(3).transpose() * force;
        joint_torque->noalias() += joint_jacobian_.bottomRows(3).transpose() * (arm.cross(force) + moment);
    }
    return joint_torque->allFinite();
}

const Eigen::VectorXd& ModelFromURDF::lower_joint_limit() const {
    return model_.lowerPositionLimit;
}

const Eigen::VectorXd& ModelFromURDF::upper_joint_limit() const {
    return model_.upperPositionLimit;
}

const Eigen::VectorXd& ModelFromURDF::upper_joint_vel() const {
    return model_.velocityLimit;
}

const Eigen::VectorXd& ModelFromURDF::upper_joint_effort() const {
    return model_.effortLimit;
}

void ModelFromURDF::check_vector_dimension(const Eigen::VectorXd& q) const {
    if (q.size() != model_.nq) {
        std::ostringstream message;
        message << "Invalid configuration size: expected " << model_.nq << ", got " << q.size();
        throw std::invalid_argument(message.str());
    }
}
