#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 机械臂空闲保持状态
 *
 * 机械臂锁定在进入时的关节角，所有关节保持位置控制，速度指令与积分项清零。
 * 作为系统的初始状态和安全回退状态。非 real_mode 且基座状态有效时，叠加
 * 基座加速度力矩前馈；其余情况退化为纯重力锁位。
 *
 * @note 此状态为 FSM 的初始状态（set_init_state("idel")）
 * @warning 进入此状态时会立即将当前位置设为目标位置，请确保机械臂已就绪
 *
 * @see FSMArmControlFactory
 */
class IDELState : public FSM {
public:
    /**
     * @brief 构造函数
     * @param name 状态名称，用于 FSM 内部标识
     * @param ctx  上下文指针，实际类型为 FSMArmControlFactory*
     * @throws std::bad_any_cast 当 ctx 无法转换为 FSMArmControlFactory* 时抛出
     */
    IDELState(const std::string& name, std::any ctx);

    /**
     * @brief 进入状态时调用
     * @param last_state 上一个状态的名称
     * @param time       进入时刻
     * @return true 进入成功；false 表示工厂或节点未就绪
     * @note 进入时会记录当前关节位置作为保持位置
     */
    bool enter(const std::string& last_state, const rclcpp::Time& time) override;

    /**
     * @brief 离开状态时调用
     * @param next_state 下一个状态的名称
     * @return 始终返回 true
     */
    bool exit(const std::string& next_state) override;

    /**
     * @brief 检查是否需要切换状态
     * @return 期望切换到的状态名称；若无需切换则返回当前状态名
     * @note 允许从空闲状态切换到任何目标状态
     */
    const std::string& check_switch() const override;

    /**
     * @brief 状态运行时周期性调用
     * @param time 当前时间
     * @return true 运行正常；false 表示工厂或指令 buffer 未就绪
     * @note 每个周期将保持位置写入指令 buffer
     */
    bool run(const rclcpp::Time& time) override;

private:
    /// 基座状态帧（由工厂层 BaseMotionProvider 统一订阅）
    using BaseSample = arm_controller::BaseMotionSample;

    /// 实时线程写、诊断定时器读的状态快照
    struct StatusSample {
        Eigen::VectorXd feedforward;
        Eigen::VectorXd gravity;
        bool base_state_valid{false};
        bool feedforward_active{false};
        double base_linear_accel_norm{0.0};
        double base_angular_accel_norm{0.0};
        int64_t stamp_ns{0};
        bool valid{false};
    };

    /// 取最新一帧基座样本；实时线程用 try_lock，失败时沿用上次缓存
    bool read_latest_base_sample(BaseSample* sample);

    /// 写保持指令；frozen=true 时清基座前馈通道，仅保留重力锁位
    void write_command(bool frozen);

    /// 缓存诊断快照（实时线程 try_lock）
    void cache_status(bool base_state_valid, bool feedforward_active, double linear_accel_norm,
                      double angular_accel_norm, int64_t stamp_ns);

    /// 200 Hz 发布 ~/idel_status（非实时线程）
    void publish_status();

    FSMArmControlFactory* factory{nullptr}; ///< 状态机工厂指针
    std::size_t joint_count_{0};            ///< 关节数量
    bool real_mode_{false};                 ///< 实机模式：基座前馈永久禁用
    std::vector<float> hold_position_;      ///< 保持位置
    std::vector<float> default_kp_;         ///< 默认位置增益
    std::vector<float> default_kd_;         ///< 默认速度增益
    std::vector<double> default_kp_param_;  ///< 位置增益参数原始值
    std::vector<double> default_kd_param_;  ///< 速度增益参数原始值

    /// 重力补偿（docs/bugs.md O6）。buffer 在构造阶段分配，run() 中不再分配内存。
    HoldGravityFeedforward gravity_;

    Eigen::VectorXd measured_;        ///< 实测关节角（电机侧）
    Eigen::VectorXd zero_;            ///< 重力前馈用零向量
    Eigen::VectorXd base_ff_torque_;  ///< 本拍基座加速度前馈（掩码/增益后）
    Eigen::VectorXd gravity_torque_;  ///< 本拍重力前馈（诊断用，不含 test_torque）
    std::vector<char> mask_;          ///< 基座前馈关节掩码
    double gain_{1.0};                ///< idel_ff_gain
    double max_resonance_hz_{30.0};   ///< idel_ff_max_resonance_hz，报告用

    std::string base_topic_;
    int64_t timeout_ns_{100'000'000};
    int64_t max_extrapolation_ns_{50'000'000};
    BaseSample last_base_;

    bool safe_rearm_entry_{false};   ///< 本次进入来自 apply_safe_hold_and_idel
    int rearm_count_{0};             ///< 连续有效样本计数
    bool ff_enabled_{false};         ///< 重启用门禁是否已完成
    bool no_source_logged_{false};   ///< 无基座源只提示一次

    StatusSample status_snapshot_;
    std::mutex status_mutex_;
    rclcpp::Publisher<robot_msgs::msg::IdelStatus>::SharedPtr status_pub_;
    rclcpp::TimerBase::SharedPtr status_timer_;
    robot_msgs::msg::IdelStatus status_msg_;

    /**
     * @brief 消费一次性的力矩脉冲自检请求并在到点时收尾（docs/bugs/O21）
     *
     * 请求由 @c ArmController 的参数回调（参数服务线程）写进
     * @c FSMArmControlFactory::test_torque 的原子量，本函数在实时线程里只做无锁读取，
     * 不查参数（实时约束）。请求要么被消费（joint 原子量清零，随后按 duration 倒计时），
     * 要么过期作废，不会无限期挂起。
     *
     * @param time 当前控制周期时间，用于计时与 30 s 过期判定
     * @note 脉冲只在 @c idel 输出：离开 idel 时本状态的局部状态随 @c exit() 清空，
     *       轨迹态不会带着脉冲跑。
     */
    void update_test_torque_pulse(const rclcpp::Time& time);

    /// 是否正在输出力矩脉冲
    bool test_pulse_active_{false};
    /// 脉冲起点（控制周期时间）
    rclcpp::Time test_pulse_start_;
    /// 本次脉冲的关节下标（0 起）
    std::size_t test_pulse_index_{0};
    /// 本次脉冲的力矩（N·m，URDF 符号）
    float test_pulse_value_{0.0f};
    /// 本次脉冲的持续时长（秒）
    double test_pulse_duration_{0.0};
};
