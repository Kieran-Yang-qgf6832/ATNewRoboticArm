#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 导纳控制状态
 *
 * 基于导纳模型实现力控制。通过估计外部力（实测力矩与模型力矩之差），
 * 结合质量-阻尼-刚度模型生成修正轨迹，实现柔顺控制。
 *
 * @note 订阅话题 "arm_admittance"，消息类型 AdmittanceCmd
 * @warning 导纳参数（质量、阻尼、刚度）需根据实际负载调整
 * @see AdmittanceCmd
 *
 * @see ServoState
 */
class AdmittanceState : public FSM {
public:
    /**
     * @brief 构造函数
     * @param name 状态名称
     * @param ctx  上下文指针
     * @throws std::bad_any_cast 当 ctx 无法转换时抛出
     */
    AdmittanceState(const std::string& name, std::any ctx);

    /**
     * @brief 进入状态时调用
     * @param last_state 上一个状态名称
     * @param time       进入时刻
     * @return true 进入成功；false 表示正运动学求解失败
     */
    bool enter(const std::string& last_state, const rclcpp::Time& time) override;

    /**
     * @brief 离开状态时调用
     * @param next_state 下一个状态名称
     * @return 始终返回 true
     */
    bool exit(const std::string& next_state) override;

    /**
     * @brief 检查是否需要切换状态
     * @return 轨迹执行完毕且收到新目标时返回目标状态名
     */
    const std::string& check_switch() const override;

    /**
     * @brief 状态运行时周期性调用
     * @param time 当前时间
     * @return true 运行正常；false 表示求解失败
     * @throws 内部捕获 Pinocchio 异常
     */
    bool run(const rclcpp::Time& time) override;

private:
    /**
     * @brief 加载导纳参数
     * @param name       参数名称
     * @param fallback   默认值
     * @param destination 目标向量
     * @note 若参数不存在或长度不匹配，使用 fallback 值
     */
    void load_admittance_parameters(const char* name, const Eigen::VectorXd& fallback, Eigen::VectorXd& destination);

    FSMArmControlFactory* factory{nullptr};     ///< 状态机工厂指针
    std::size_t joint_count_{0};                ///< 关节数量
    std::size_t task_dof_{6};                   ///< 任务空间自由度
    bool trajectory_active_{false};             ///< 轨迹激活标志
    rclcpp::Time traj_start_time_;              ///< 轨迹开始时间
    rclcpp::Time last_update_time_;             ///< 上次更新时间
    Trajectory traj;                            ///< 轨迹对象
    Point point;                                ///< 当前轨迹点
    Eigen::VectorXd joint_pos_;                 ///< 关节位置
    Eigen::VectorXd joint_velocity_;            ///< 关节速度
    Eigen::VectorXd joint_acceleration_;        ///< 关节加速度
    Eigen::VectorXd model_torque_;              ///< 模型力矩
    Eigen::VectorXd torque_residual_;           ///< 力矩残差（估计外力）
    Eigen::VectorXd task_force_;                ///< 任务空间力
    Eigen::VectorXd task_position_;             ///< 任务空间位置
    Eigen::VectorXd desired_task_position_;     ///< 期望任务空间位置
    Eigen::VectorXd desired_task_velocity_;     ///< 期望任务空间速度
    Eigen::VectorXd desired_task_acceleration_; ///< 期望任务空间加速度
    Eigen::VectorXd position_error_;            ///< 位置误差
    Eigen::VectorXd velocity_error_;            ///< 速度误差
    Eigen::VectorXd torque_;                    ///< 关节力矩
    Eigen::VectorXd admittance_mass_;           ///< 导纳质量参数
    Eigen::VectorXd admittance_damping_;        ///< 导纳阻尼参数
    Eigen::VectorXd admittance_stiffness_;      ///< 导纳刚度参数
    std::vector<float> default_kp_;             ///< 默认位置增益
    std::vector<float> default_kd_;             ///< 默认速度增益
    std::vector<float> hold_position_;          ///< 锁存的保持位置（轨迹未激活时使用）
    std::vector<double> default_kp_param_;      ///< 位置增益参数原始值
    std::vector<double> default_kd_param_;      ///< 速度增益参数原始值

    /// 保持路径的重力前馈（docs/bugs.md O7）。轨迹未激活时用它补掉重力静差。
    HoldGravityFeedforward gravity_;

    rclcpp::Subscription<robot_msgs::msg::AdmittanceCmd>::SharedPtr admittance_cmd_sub_; ///< 导纳指令订阅
};
