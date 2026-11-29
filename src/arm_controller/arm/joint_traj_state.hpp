#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 关节空间轨迹跟踪状态
 *
 * 接收关节空间轨迹点，通过逆动力学求解关节力矩指令。
 * 支持位置、速度、加速度前馈和力矩前馈。
 *
 * @note 订阅话题 "arm_joint_traj"，消息类型 JointTrajCmd
 * @warning 轨迹执行期间忽略新的轨迹指令
 *
 * @see CartTrajState
 */
class JointTrajState : public FSM {
public:
    /**
     * @brief 轨迹执行阶段枚举
     */
    enum class TrajPhase {
        STOP,   ///< 停止状态，等待新轨迹
        MOVING, ///< 轨迹执行中
    };

    /**
     * @brief 构造函数
     * @param name 状态名称
     * @param ctx  上下文指针
     * @throws std::bad_any_cast 当 ctx 无法转换时抛出
     */
    JointTrajState(const std::string& name, std::any ctx);

    /**
     * @brief 进入状态时调用
     * @param last_state 上一个状态名称
     * @param time       进入时刻
     * @return true 进入成功；false 表示工厂或模型未就绪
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
     * @return 轨迹停止且收到新目标时返回目标状态名
     */
    const std::string& check_switch() const override;

    /**
     * @brief 状态运行时周期性调用
     * @param time 当前时间
     * @return true 运行正常；false 表示求解失败或数据异常
     * @throws 内部捕获 Pinocchio 异常并记录警告日志
     */
    bool run(const rclcpp::Time& time) override;

private:
    Point point;                            ///< 当前轨迹点（预分配 buffer）
    TrajPhase state{TrajPhase::STOP};       ///< 当前轨迹阶段
    Trajectory traj;                        ///< 轨迹对象
    rclcpp::Time traj_start_time_;          ///< 轨迹开始时间
    Eigen::VectorXd torque;                 ///< 关节力矩
    std::vector<float> default_kp_;         ///< 默认位置增益
    std::vector<float> default_kd_;         ///< 默认速度增益
    std::vector<float> hold_position_;      ///< 锁存的保持位置（进入锁实测、轨迹结束锁最后一帧命令，O19）
    std::vector<double> default_kp_param_;  ///< 位置增益参数原始值
    std::vector<double> default_kd_param_;  ///< 速度增益参数原始值
    std::size_t joint_count_{0};            ///< 关节数量
    FSMArmControlFactory* factory{nullptr}; ///< 状态机工厂指针

    /// 保持路径的重力前馈（docs/bugs.md O7）。等待轨迹到达期间用它补掉重力静差。
    HoldGravityFeedforward gravity_;

    rclcpp::Subscription<robot_msgs::msg::JointTrajCmd>::SharedPtr joint_trajectory_cmd_sub_; ///< 关节轨迹指令订阅

    /**
     * @brief 多路点轨迹指令回调（非实时线程）
     *
     * 仅在 @c state == TrajPhase::STOP 时受理：第一个节点取**上一帧关节命令**
     * （不是实测，见 O19 的参考连续性），其余为用户路点，交给 @ref WaypointTrajectory
     * 规划一次。规划成功才切到 MOVING；
     * 失败只置 @c waypoint_plan_failed_，由 run() 统一走失效安全路径。
     */
    void on_waypoint_command(const robot_msgs::msg::WaypointTrajCmd& msg);

    /// 采样已规划的多路点轨迹并写指令；失败/到达终点时返回相应状态
    bool run_waypoint_motion(const rclcpp::Time& time);

    /// 多路点 C3 轨迹（WaypointTrajCmd）。规划只在订阅回调里做一次，run() 只采样。
    WaypointTrajectory waypoint_traj_;              ///< 规划器（构造期预分配）
    bool waypoint_active_{false};                   ///< 多路点轨迹正在执行
    bool waypoint_plan_failed_{false};              ///< 规划失败，等待 run() 统一处置
    Eigen::VectorXd waypoint_max_vel_;              ///< 关节速度上限（构造期解析）
    Eigen::VectorXd waypoint_max_acc_;              ///< 关节加速度上限（构造期解析）
    Eigen::VectorXd waypoint_max_jerk_;             ///< 关节 jerk 上限（构造期解析）
    Eigen::VectorXd waypoint_pos_;                  ///< 采样位置（构造期分配）
    Eigen::VectorXd waypoint_vel_;                  ///< 采样速度（构造期分配）
    Eigen::VectorXd waypoint_acc_;                  ///< 采样加速度（构造期分配）
    Eigen::VectorXd waypoint_jerk_;                 ///< 采样 jerk（构造期分配）
    rclcpp::Subscription<robot_msgs::msg::WaypointTrajCmd>::SharedPtr waypoint_cmd_sub_; ///< 多路点指令订阅
    rclcpp::Publisher<std_msgs::msg::Float64>::SharedPtr waypoint_duration_pub_;         ///< 实际规划总时长
};
