#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 基座运动补偿 / 末端惯性空间保持状态
 *
 * 语义：机械臂基座在 world 系里按 x/y 平移 + yaw 转向运动，末端在 world 系里保持
 * 进入状态那一刻的**任务空间目标**不变。目标维度由当前 @c TaskMapping 决定：
 * - 六轴 @c full_6dof：保持完整 6 维位姿（位置 + 姿态）；
 * - 六轴 @c tool_axis_5d：保持位置 + 工具指向（绕工具轴滚转不控）；
 * - 四轴 @c xyz_q4：保持 [x, y, z, q4]，q4 是 joint4 关节角（进入时锁存，基座运动
 *   不改变它），工具指向随基座自然变化；没有姿态保持目标。
 *
 * 控制律（运动学补偿）：
 * -# 每拍把 world 系 6D 目标左乘 @c T_world_base⁻¹ 变到 base 系，再经
 *    @c TaskMapping::target_from_pose 投影到当前任务维度（关节维度随后用锁存值覆盖）；
 * -# 用上一拍解作种子做一次阻尼最小二乘逆解，得到关节位置指令；
 * -# 用基座旋量算期望任务速度 @c (-v_base - ω_base × p_target)，姿态分量只在
 *    6 维任务下为 @c -ω_base；关节维度（四轴 q4）不参与速度前馈；
 * -# 力矩仍走现有的重力前馈（RNEA，@c dq = ddq = 0），刚度取 @c inertial_hold_kp/kd。
 *
 * 坐标与时序：
 * - 基座位姿/速度/加速度来自话题 @c base_motion_topic（默认 @c base_motion_state，
 *   消息 @c robot_msgs/msg/BaseMotionState），订阅在构造期建立、实时路径只做定长拷贝；
 * - 消息按时间戳用 v/a 外推到当前控制周期时刻（外推量受 @c inertial_hold_max_extrapolation
 *   限幅），补偿运输与调度延迟；
 * - 基座只有 x/y/yaw，基座始终水平，所以 base 系下重力方向恒定，现有 FK/Jacobian/RNEA
 *   全部可以直接复用，不需要浮动基座模型。
 *
 * 失效安全（与本仓库其他状态的约定一致：状态只报告，不自己改期望状态）：
 * - 基座话题超过 @c base_state_timeout 未更新：**冻结**关节指令（沿用上一拍位置、
 *   速度前馈置零）并限流 ERROR，不切状态——失去世界系参照时只有冻结不会产生突跳；
 * - 逆解不收敛（基座跑远、目标超出可达集）：同样沿用上一拍指令并限流 WARN；
 * - @c real_mode 下拒绝进入（实机没有基座话题，属于配置错误而不是运行期故障）。
 *
 * @note 进入时快照「当前实测末端位姿」作为 world 目标，全程不变。
 * @warning 实时路径（run）不做参数查询与动态内存分配；话题内容只在锁内做定长拷贝。
 */
class InertialHoldState : public FSM {
public:
    /**
     * @brief 构造函数：读取参数、分配 buffer、建立基座话题订阅与状态发布器
     * @param name 状态名称（"inertial_hold"）
     * @param ctx  上下文指针，实际类型为 FSMArmControlFactory*
     */
    InertialHoldState(const std::string& name, std::any ctx);

    /// 快照当前实测末端位姿作为 world 目标，并把指令初始化成当前位置保持
    bool enter(const std::string& last_state, const rclcpp::Time& time) override;

    /// 恢复被本状态改写的求解器迭代上限
    bool exit(const std::string& next_state) override;

    /// 允许被任意 exp_state 切走（与 idel 一致）
    const std::string& check_switch() const override;

    /// 每拍：取基座状态 → 外推 → 逆解 → 速度前馈 → 写指令 → 记录误差
    bool run(const rclcpp::Time& time) override;

private:
    /// 基座状态的一帧快照（由工厂层的 BaseMotionProvider 统一订阅，见 base_motion_types.hpp）
    using BaseSample = arm_controller::BaseMotionSample;

    /// 发布给外部诊断用的快照（实时线程写、定时器读）
    struct StatusSample {
        Eigen::Isometry3d target{Eigen::Isometry3d::Identity()};
        Eigen::Isometry3d actual{Eigen::Isometry3d::Identity()};
        double position_error{0.0};
        double orientation_error{0.0};
        /// 任务末尾关节维度（四轴 joint4）的误差（rad）；无关节维度时恒 0
        double q4_error{0.0};
        bool base_state_valid{false};
        bool ik_converged{false};
        int64_t stamp_ns{0};
        bool valid{false};
    };

    /// 取最新一帧基座状态；没有收到过返回 false（实时线程用 try_lock，拿不到锁沿用上次）
    bool read_latest_base_sample(BaseSample* sample);

    /// 写指令：position = hold_position_，velocity = frozen ? 0 : joint_vel_cmd_，力矩 = 重力前馈
    void write_command(bool frozen);

    /// 记录一帧诊断快照（实时线程 try_lock，拿不到就丢弃本周期）
    void cache_status(const Eigen::Isometry3d& target, const Eigen::Isometry3d& actual, double position_error,
                      double orientation_error, double q4_error, bool base_state_valid, bool ik_converged,
                      int64_t stamp_ns);

    /// 定时器回调（非实时线程）：把 StatusSample 发布成 ~/inertial_hold_status
    void publish_status();

    FSMArmControlFactory* factory{nullptr}; ///< 状态机工厂指针
    std::size_t joint_count_{0};            ///< 关节数量
    bool real_mode_{false};                 ///< 实机模式（本状态不可用）

    std::vector<float> kp_;                 ///< 本状态位置增益
    std::vector<float> kd_;                 ///< 本状态速度增益
    std::vector<double> kp_param_;          ///< 位置增益参数原始值
    std::vector<double> kd_param_;          ///< 速度增益参数原始值
    std::vector<float> hold_position_;      ///< 冻结/保持时下发的关节位置

    Eigen::Index task_dim_{6};        ///< 任务空间维度（6 轴 6、4 轴 4）
    Eigen::Index position_dim_{3};    ///< 任务坐标中位置分量个数
    Eigen::Index joint_dim_{0};       ///< 任务末尾直接等于关节角的维度数（四轴 1）

    Eigen::VectorXd measured_;              ///< 实测关节角（run 内缓存）
    Eigen::VectorXd seed_;                  ///< 逆解种子 = 上一拍解
    Eigen::VectorXd joint_vel_cmd_;         ///< 关节速度前馈
    Eigen::VectorXd pose6_;                 ///< 6 维位姿缓冲 [x, y, z, rx, ry, rz]
    Eigen::VectorXd task_target_;           ///< base 系任务目标（长度 = task_dim_）
    Eigen::VectorXd task_velocity_;         ///< base 系期望任务速度（长度 = task_dim_）
    Eigen::VectorXd locked_joint_target_;   ///< 进入时锁存的关节维度目标（长度 = joint_dim_）
    Eigen::VectorXd zero_;                  ///< 重力前馈用的零向量
    Eigen::Isometry3d world_target_;        ///< world 系保持目标（进入时快照）

    HoldGravityFeedforward gravity_;        ///< 保持路径共用的重力前馈

    BaseSample last_base_;                  ///< run 侧上一次成功读到的基座状态（锁竞争时沿用）
    std::string base_topic_;                ///< 基座话题名（仅用于日志）

    StatusSample status_snapshot_;          ///< 状态快照（实时线程写）
    std::mutex status_mutex_;               ///< 保护 status_snapshot_（实时线程只 try_lock）

    int64_t timeout_ns_{100'000'000};       ///< 基座话题超时（ns），参数 base_state_timeout
    int64_t max_extrapolation_ns_{50'000'000}; ///< 外推上限（ns），参数 inertial_hold_max_extrapolation
    int ik_iterations_{10};                 ///< 单次逆解迭代上限，参数 inertial_hold_ik_iterations
    double velocity_ff_scale_{1.0};         ///< 速度前馈缩放，参数 inertial_hold_velocity_ff（0 = 关闭，用于 A/B）

    rclcpp::Subscription<robot_msgs::msg::BaseMotionState>::SharedPtr base_sub_; ///< 基座状态订阅
    rclcpp::Publisher<robot_msgs::msg::InertialHoldStatus>::SharedPtr status_pub_; ///< 诊断发布器
    rclcpp::TimerBase::SharedPtr status_timer_; ///< 诊断发布定时器（200 Hz，非实时线程）
    robot_msgs::msg::InertialHoldStatus status_msg_; ///< 预分配的发布消息
};
