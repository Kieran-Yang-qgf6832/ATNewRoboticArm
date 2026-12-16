#pragma once

#include <Eigen/Dense>

#include "payload_types.hpp"

class ModelBase{
public:
    ModelBase() = default;
    virtual ~ModelBase() = default;
    virtual int dof() const = 0;
    virtual Eigen::Isometry3d forward_kinematics(const Eigen::VectorXd& q) const = 0;
    virtual bool geometric_jacobian(const Eigen::VectorXd& q, Eigen::MatrixXd* jacobian) const = 0;

    virtual bool inverse_dynamic(const Eigen::VectorXd& q,
                                 const Eigen::VectorXd& dq,
                                 const Eigen::VectorXd& ddq,
                                 Eigen::VectorXd* joint_torque) = 0;

    /**
     * @brief 末端负载作为刚体加入逆动力学
     *
     * 在 link6（end_effector_frame）上附加一个均匀长方体负载，按完整刚体计算
     * 重力、平动惯性与转动惯量对关节力矩的贡献。q/dq/ddq 与 inverse_dynamic 同语义。
     */
    virtual bool payload_torque(const Eigen::VectorXd& q,
                                const Eigen::VectorXd& dq,
                                const Eigen::VectorXd& ddq,
                                const PayloadParams& payload,
                                Eigen::VectorXd* joint_torque) = 0;

    /**
     * @brief 基座运动引起的关节力矩前馈（固定基座模型 + 惯性耦合项）
     *
     * 输入是基座在**基座系**下的线加速度、角速度、角加速度；输出是保持关节角
     * 相对基座不变所需的附加关节力矩（N·m，URDF 符号），不含重力项：
     *
     *   tau = sum_i Jp_i^T m_i (a_b + alpha_b x r_i + omega_b x (omega_b x r_i))
     *       + sum_i Jw_i^T (I_i alpha_b + omega_b x I_i omega_b)
     *
     * 其中 r_i 是连杆 i 质心相对基座原点的位置，Jp/Jw 是质心处的线/角雅可比。
     * 线加速度项与「把重力改成 g - a_b 后重算 RNEA 再减去原 RNEA」逐位等价
     * （离线单元测试校验），角度项必须单独保留，否则 yaw 转向会被静默丢掉。
     *
     * 实时约束：调用方保证 q 尺寸正确；实现内部只用构造期分配的 buffer。
     */
    virtual bool base_motion_torque(const Eigen::VectorXd& q,
                                    const Eigen::Vector3d& linear_acceleration,
                                    const Eigen::Vector3d& angular_velocity,
                                    const Eigen::Vector3d& angular_acceleration,
                                    Eigen::VectorXd* joint_torque) = 0;

    virtual const Eigen::VectorXd& lower_joint_limit() const = 0; 
    virtual const Eigen::VectorXd& upper_joint_limit() const = 0;
    virtual const Eigen::VectorXd& upper_joint_vel() const = 0;
    virtual const Eigen::VectorXd& upper_joint_effort() const = 0;
};
