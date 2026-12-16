#pragma once

#include "modelbase.hpp"
#include <pinocchio/algorithm/frames.hpp>
#include <pinocchio/algorithm/jacobian.hpp>
#include <pinocchio/algorithm/kinematics.hpp>
#include <pinocchio/algorithm/rnea.hpp>
#include <pinocchio/multibody/data.hpp>
#include <pinocchio/multibody/model.hpp>

class ModelFromURDF : public ModelBase{
public:
    explicit ModelFromURDF(const std::string& file_name,const std::string &end_link_name);

    int dof() const override;
    Eigen::Isometry3d forward_kinematics(const Eigen::VectorXd& q) const override;
    bool geometric_jacobian(const Eigen::VectorXd& q, Eigen::MatrixXd* jacobian) const override;
    bool inverse_dynamic(const Eigen::VectorXd& q,
                         const Eigen::VectorXd& dq,
                         const Eigen::VectorXd& ddq,
                         Eigen::VectorXd* joint_torque) override;
    bool payload_torque(const Eigen::VectorXd& q,
                        const Eigen::VectorXd& dq,
                        const Eigen::VectorXd& ddq,
                        const PayloadParams& payload,
                        Eigen::VectorXd* joint_torque) override;
    bool base_motion_torque(const Eigen::VectorXd& q,
                            const Eigen::Vector3d& linear_acceleration,
                            const Eigen::Vector3d& angular_velocity,
                            const Eigen::Vector3d& angular_acceleration,
                            Eigen::VectorXd* joint_torque) override;
    const Eigen::VectorXd& lower_joint_limit() const override; 
    const Eigen::VectorXd& upper_joint_limit() const override;
    const Eigen::VectorXd& upper_joint_vel() const override;
    const Eigen::VectorXd& upper_joint_effort() const override;

private:
    void check_vector_dimension(const Eigen::VectorXd& q) const;

    pinocchio::Model model_;
    mutable pinocchio::Data data_;
    /// base_motion_torque 专用 Data：与 RNEA/FK 的 data_ 隔离，避免上次调用残留的
    /// oMi/J 混进本轮（共享 Data 时实测同一位形的前馈会随调用历史变化）。
    mutable pinocchio::Data base_motion_data_;
    /// payload_torque 专用 Data：与 RNEA/FK 的 data_ 隔离。
    mutable pinocchio::Data payload_data_;
    pinocchio::FrameIndex end_effector_frame_id_{0};
    /// 6×nv 关节雅可比缓冲：构造期分配，base_motion_torque() 每拍复用，避免实时分配。
    mutable Eigen::Matrix<double, 6, Eigen::Dynamic> joint_jacobian_;
    /// payload_torque 专用的 link6 雅可比缓冲（6×nv）。
    mutable Eigen::Matrix<double, 6, Eigen::Dynamic> payload_jacobian_;
};
