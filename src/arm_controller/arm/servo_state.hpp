#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 伺服控制状态
 *
 * 接收速度指令，通过积分生成期望位置，再通过逆运动学和逆动力学
 * 求解关节指令。支持笛卡尔空间速度伺服和力前馈。
 *
 * @note 订阅话题 "arm_servo"，消息类型 ServoCtrlCmd
 * @warning 速度积分可能导致位置漂移，需定期校正
 *
 * @see AdmittanceState
 */
class ServoState : public FSM {
public:
    /**
     * @brief 构造函数
     * @param name 状态名称
     * @param ctx  上下文指针
     * @throws std::bad_any_cast 当 ctx 无法转换时抛出
     */
    ServoState(const std::string& name, std::any ctx);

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
     * @return 收到新目标时返回目标状态名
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
    FSMArmControlFactory* factory{nullptr};                                             ///< 状态机工厂指针
    std::size_t joint_count_{0};                                                        ///< 关节数量
    std::size_t task_dof_{6};                                                           ///< 任务空间自由度
    rclcpp::Time last_update_time_;                                                     ///< 上次更新时间
    Eigen::VectorXd joint_pos_;                                                         ///< 关节位置
    Eigen::VectorXd joint_velocity_;                                                    ///< 关节速度
    Eigen::VectorXd task_position_;                                                     ///< 任务空间位置
    Eigen::VectorXd desired_task_position_;                                             ///< 期望任务空间位置
    Eigen::VectorXd desired_task_velocity_;                                             ///< 期望任务空间速度
    Eigen::VectorXd desired_task_acceleration_;                                         ///< 期望任务空间加速度
    Eigen::VectorXd task_force_;                                                        ///< 任务空间力
    Eigen::VectorXd torque_;                                                            ///< 关节力矩
    std::vector<float> default_kp_;                                                     ///< 默认位置增益
    std::vector<float> default_kd_;                                                     ///< 默认速度增益
    std::vector<double> default_kp_param_;                                              ///< 位置增益参数原始值
    std::vector<double> default_kd_param_;                                              ///< 速度增益参数原始值

    rclcpp::Subscription<robot_msgs::msg::ServoCtrlCmd>::SharedPtr servo_ctrl_cmd_sub_; ///< 伺服指令订阅
};
