#pragma once

#include "kinematic.hpp"
#include <Eigen/Dense>
#include <memory>
#include <string>

class ArmSolve {
public:
    ArmSolve(std::shared_ptr<ModelBase> model, std::shared_ptr<TaskMapping> task_mapping);

    // 任务空间目标到关节空间解（阻尼最小二乘迭代）。
    // @param task_pos  任务空间目标位姿（6 维）
    // @param joint_pos 既作输入又作输出：输入为迭代初值，应传入当前实测关节角；
    //                  求解失败时其内容保持不变（不会清零）。
    bool inverse_kinematic(const Eigen::VectorXd& task_pos, Eigen::VectorXd* joint_pos);

    /// 设置按轨迹生效的收敛容差与零空间偏好权重（仅标量赋值，实时路径安全）
    /// @param tolerance >0 时替代 IKSolver::Tuning::tolerance（米）；<=0 用默认值
    /// @param axis_tolerance >0 时启用位置/工具轴分离判据（弧度）；<=0 用单一误差范数
    /// @param nullspace_weight 0 = 关闭偏好
    /// @param axis_accept_tolerance >0 时工具轴的通过容差（弧度，应 >= axis_tolerance）；
    ///        <=0 表示与收敛容差相同（严格行为）
    /// @param position_accept_tolerance >0 时位置的通过容差（米，应 >= tolerance）；
    ///        <=0 表示与收敛容差相同（严格行为）
    void set_solve_options(double tolerance, double axis_tolerance, double nullspace_weight,
                           double axis_accept_tolerance = 0.0, double position_accept_tolerance = 0.0);

    /// 设置/清除零空间偏好的参考位形（轨迹起点关节角）
    void set_posture_reference(const Eigen::VectorXd& reference);
    void clear_posture_reference();

    /// 限制单次 inverse_kinematic() 的迭代上限（<= 0 恢复默认 200）
    /// @note 实例状态：仅 inertial_hold 这类「每拍热启动」的调用方改它，离开时须恢复 0
    void set_iteration_limit(int limit);

    // 关节空间状态到用户定义的任务空间状态。
    bool forward_kinematic(const Eigen::VectorXd& joint_pos, Eigen::VectorXd* task_pos);

    // 使用用户定义任务空间速度、加速度和力计算关节力矩。
    // @param error 可选错误原因；为 nullptr 时诊断路径零分配，实时调用方不需要传。
    bool inverse_dynamic(
        const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& task_vel, const Eigen::VectorXd& task_acc,
        const Eigen::VectorXd& task_force, Eigen::VectorXd* joint_torque, std::string* error = nullptr);

    // 将任务空间速度映射到关节空间速度，复用预分配的雅可比求解器。
    bool inverse_velocity(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& task_vel, Eigen::VectorXd* joint_vel,
                          std::string* error = nullptr);

    // 根据关节力矩残差计算用户定义任务空间受力。
    bool static_force(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& joint_torque_residual,
                      Eigen::VectorXd* task_force, std::string* error = nullptr);

    /// @return 上一次 inverse_kinematic() 的残余任务空间误差范数，用于诊断
    double last_ik_error_norm() const;

    /// @return 上一次 inverse_kinematic() 的误差位置分量范数（米），用于诊断
    double last_ik_position_error_norm() const;

    /// @return 上一次 inverse_kinematic() 的误差姿态分量范数（弧度），用于诊断
    double last_ik_axis_error_norm() const;

    /// @return 上一次 inverse_kinematic() 是否只在放宽的通过容差下才判为成功
    bool last_ik_used_relaxed_axis() const;

    /// @return 上一次 inverse_kinematic() 是否靠位置通过容差才判成功（停在最近可达位姿）
    bool last_ik_used_relaxed_position() const;

    /// @return 上一次 inverse_kinematic() 实际使用的迭代次数，用于诊断
    int last_ik_iterations() const;

    /// @return 上一次 inverse_kinematic() 的结果，用于区分「不可达」与「数值失败」
    IKSolver::SolveResult last_ik_result() const;

private:
    struct Workspace {
        Eigen::VectorXd finite_joint_pos;
        Eigen::VectorXd joint_vel;
        Eigen::VectorXd jacobian_velocity;
        Eigen::VectorXd task_acc_rhs;
        Eigen::VectorXd joint_acc;
        Eigen::VectorXd task_force_torque;
        Eigen::MatrixXd jacobian;
        Eigen::MatrixXd next_jacobian;
        Eigen::MatrixXd jacobian_delta;
        Eigen::MatrixXd jacobian_transpose;
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> jacobian_solver;
        Eigen::CompleteOrthogonalDecomposition<Eigen::MatrixXd> static_force_solver;
    };

    std::shared_ptr<ModelBase> model_;
    std::shared_ptr<IKSolver> ik_solver_;
    int task_dim_{6}; ///< 当前任务空间维度，取自 TaskMapping
    Workspace workspace_;
};
