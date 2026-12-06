#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 笛卡尔空间轨迹跟踪状态
 *
 * 接收笛卡尔空间轨迹点，通过逆运动学和逆动力学求解关节指令。
 * 支持位置、速度、加速度前馈和力矩前馈。
 *
 * @note 订阅话题 "arm_cart_traj"，消息类型 CartTrajCmd
 * @warning 轨迹执行期间忽略新的轨迹指令
 *
 * @see JointTrajState
 * @see Trajectory
 */
class CartTrajState : public FSM {
public:
    /**
     * @brief 轨迹执行阶段枚举
     */
    enum class TrajPhase {
        STOP,   ///< 停止状态，等待新轨迹
        MOVING, ///< 轨迹执行中
        HOLD,   ///< world 保持子相：轨迹已走完，继续把末端钉在 world 锚点
    };

    /**
     * @brief 构造函数
     * @param name 状态名称
     * @param ctx  上下文指针
     * @throws std::bad_any_cast 当 ctx 无法转换时抛出
     */
    CartTrajState(const std::string& name, std::any ctx);

    /**
     * @brief 进入状态时调用
     * @param last_state 上一个状态名称
     * @param time       进入时刻
     * @return true 进入成功；false 表示工厂或求解器未就绪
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
    Eigen::VectorXd joint_pos_;             ///< 关节位置
    Eigen::VectorXd torque_;                ///< 关节力矩
    Eigen::VectorXd task_force_;            ///< 任务空间力
    std::vector<float> default_kp_;         ///< 默认位置增益
    std::vector<float> default_kd_;         ///< 默认速度增益
    std::vector<float> hold_position_;      ///< 锁存的保持位置（进入锁实测、轨迹结束锁最后一帧命令，O19）
    std::vector<double> default_kp_param_;  ///< 位置增益参数原始值
    std::vector<double> default_kd_param_;  ///< 速度增益参数原始值
    std::size_t joint_count_{0};            ///< 关节数量
    std::size_t task_dof_{6};               ///< 任务空间自由度
    FSMArmControlFactory* factory{nullptr}; ///< 状态机工厂指针

    /// 保持路径的重力前馈（docs/bugs.md O7）。等待轨迹到达期间用它补掉重力静差。
    HoldGravityFeedforward gravity_;

    /// 下发前可达性预检（docs/bugs.md O2）。全部在构造阶段分配，run() 中不再分配内存。
    /// 6 维轨迹只查终点：单次逆解实测最坏约 386 us（200 次迭代），一个控制周期 2 ms。
    /// position-only 轨迹额外查若干等分中间点（绝对目标可能跨越半个工作空间），
    /// 次数受 kMaxPrecheckSamples 限制，保证 (1 + samples) × 386 us < 2 ms。
    bool precheck_pending_{false};                  ///< 是否有一条新轨迹等待预检
    Eigen::VectorXd precheck_target_;               ///< 待检终点（6 维）
    std::vector<Eigen::VectorXd> precheck_samples_; ///< 等分中间点池（构造期分配）
    int precheck_count_{0};                         ///< 本次实际启用的中间点数
    Eigen::VectorXd precheck_seed_;                 ///< 预检用的关节角种子（当前实测关节角）
    Eigen::VectorXd precheck_solution_;             ///< 预检的解算结果

    /// 当前轨迹的任务空间模式（由 CartTrajCmd.mode 决定，默认 6 维）
    PoseMode pose_mode_{PoseMode::kFullPose};
    /// 位置收敛容差（米）：迭代停止判据，参数 pos_move_convergence_tolerance。
    /// 必须保持紧值（默认 1 mm），否则热启动解在容差内会让命令变成阶梯式跳变。
    double position_convergence_tolerance_{1e-3};
    /// 位置通过容差（米）：参数 pos_move_tolerance；迭代跑完仍未收敛时，停滞点
    /// 位置误差在该值以内仍判成功（允许停在最近可达位姿）。
    double position_accept_tolerance_{1e-3};
    /// 单条轨迹的位置通过容差覆盖值（米）：来自 CartTrajCmd.position_pass_tolerance。
    /// 0 = 使用 position_accept_tolerance_；非 0 时与收敛容差取 max。
    double position_accept_tolerance_override_{0.0};
    /// 工具 z 轴的收敛容差（弧度）：迭代一进入就停，保证能对齐的目标精确对齐
    double axis_convergence_tolerance_{1.7453292519943296e-2}; ///< 1°
    /// 工具 z 轴的通过容差（弧度）；仅 position-and-axis 模式使用，与任务层验收同值
    double axis_accept_tolerance_{8.726646259971648e-2}; ///< 5°
    double nullspace_weight_{0.0};
    Eigen::VectorXd posture_reference_;            ///< 位置约束轨迹起点的关节角（构造期分配）
    /// 位置约束类轨迹的预检中间采样点数（构造期按实时预算 clamp）
    int precheck_sample_count_{0};
    /// 实机模式：teach_pendant / measure 等物理上不成立的状态在切入前被拒绝
    bool real_mode_{false};
    /// 位置约束类轨迹（position-only / position-and-axis）与笛卡尔多路点的放行开关。
    /// 默认 false：在下发任何运动前拒绝并回 idel。与 real_mode 解耦，实机验证后再打开。
    bool allow_constrained_traj_{false};
    bool reject_constrained_traj_{false};

    /**
     * @brief 对一个 6 维目标做一次逆解，确认可达
     * @param target   待检目标（6 维；position-only / position-and-axis 下姿态分量按模式投影）
     * @param[out] residual 不可达时写入「最近可达位姿到目标还有多远」，否则写 0
     * @return 目标可达返回 true
     */
    bool check_target_reachable(const Eigen::VectorXd& target, double* residual);

    /**
     * @brief 轨迹启动前的锚定（实时线程）
     *
     * 补偿开启时等待第一帧基座样本并快照 `T_world_base(0)`，锚定成功后才启动轨迹时钟；
     * 超过 @c base_state_timeout 仍无样本则降级为基座系语义（补偿关闭）并告警。
     *
     * @return true = 已启动（或已降级启动）；false = 还在等待，本拍应保持当前命令
     */
    bool begin_motion(const rclcpp::Time& time);

    /**
     * @brief 取一帧可用的基座样本（含外推与超时判定）
     * @param[out] extrapolated 外推后的样本
     * @param[out] age_ns       样本原始时间戳距控制时刻的时长（可空）
     * @return 首帧未到或超时时返回 false
     */
    bool fetch_base_sample(const rclcpp::Time& time, BaseMotionSample* extrapolated, int64_t* age_ns);

    /// world 保持子相：每拍用同一锚点解 IK 到轨迹终点（world 固定）
    bool run_world_hold(const rclcpp::Time& time);

    /**
     * @brief 冻结本拍：保持上一帧命令、前馈通道清零，并累计冻结时长
     * @return 仍可继续冻结返回 true；超过 @c base_comp_freeze_fault_s 返回 false（调用方应报故障）
     */
    bool freeze_command(const rclcpp::Time& time);

    /// 进入冻结（幂等）
    void mark_frozen(const rclcpp::Time& time);

    /**
     * @brief 本拍成功跑完，提交冻结偏移（把冻结时长累进轨迹时钟）
     *
     * 只在「位姿补偿 + IK + 逆动力学 + 写指令」全部成功的周期调用。不能在取到
     * 基座样本时就清冻结：IK 失败会和样本可用交替出现，那样冻结计时每拍归零，
     * 「冻结超过故障阈值切 idel」永远触发不了。
     *
     * @param effective_offset_ns 本拍实际使用的偏移（含本次冻结时长）
     * @param time 当前时刻，仅用于日志
     */
    void commit_freeze(int64_t effective_offset_ns, const rclcpp::Time& time);

    /// 记录一帧诊断快照（实时线程 try_lock，拿不到就丢弃本周期）
    void cache_status(const rclcpp::Time& time, bool base_state_valid, bool comp_active, bool frozen, double age_ms,
                      bool ik_converged, int ik_iterations);

    /// 定时器回调（非实时线程）：把快照发布成 ~/cart_traj_status
    void publish_status();

    /**
     * @brief 多路点轨迹指令回调（非实时线程）
     *
     * 仅在 @c state == TrajPhase::STOP 时受理：校验消息后逐点逆解得到关节路点，
     * 再交给 @ref WaypointTrajectory 规划一次。规划成功才切到 MOVING；
     * 失败只置 @c waypoint_plan_failed_，由 run() 统一走失效安全路径。
     */
    void on_waypoint_command(const robot_msgs::msg::WaypointTrajCmd& msg);

    /// 采样已规划的多路点轨迹并写指令；失败/到达终点时返回相应状态
    bool run_waypoint_motion(const rclcpp::Time& time);

    // ---- 基座位姿补偿（world 锚定）----
    /// base_comp_enable 参数：开启后本状态把笛卡尔目标冻结在 world（构造期读取）
    bool comp_enabled_{false};
    /// 当前这段轨迹是否真的在补偿（锚点已建立且基座状态有效）
    bool comp_active_{false};
    /// 轨迹已装载但还没锚定/启动（等待第一帧基座样本）
    bool start_pending_{false};
    BaseCompensator compensator_;               ///< 持有 T_world_base(0)，做位姿/速度/加速度补偿
    BaseMotionSample last_base_;                ///< 实时线程缓存的最近一帧（锁竞争时沿用）
    int64_t comp_timeout_ns_{100'000'000};      ///< 首帧/断流超时（ns），参数 base_state_timeout
    int64_t comp_extrapolation_ns_{5'000'000};  ///< 运动态外推上限（ns），参数 base_comp_extrapolation_s
    int64_t comp_freeze_warn_ns_{50'000'000};   ///< 冻结告警阈值（ns）
    int64_t comp_freeze_fault_ns_{1'000'000'000}; ///< 冻结转故障阈值（ns）
    int64_t frozen_since_ns_{0};                ///< 本次冻结起点（ns），0 = 未冻结
    int64_t freeze_offset_ns_{0};               ///< 累计冻结时长（ns），用于把轨迹时钟往后移
    int ik_iterations_{10};                     ///< 补偿时的 IK 迭代上限，参数 cart_traj_ik_iterations
    uint32_t ik_failure_count_{0};              ///< 累计 IK 失败拍数
    uint32_t limit_reject_count_{0};            ///< 累计「解超关节限位」拍数
    Eigen::VectorXd comp_pose_;                 ///< 补偿后的 6 维目标（预分配）
    Eigen::VectorXd comp_vel_;                  ///< 补偿后的任务速度（预分配）
    Eigen::VectorXd comp_acc_;                  ///< 补偿后的任务加速度（预分配）
    Eigen::VectorXd hold_pose_;                 ///< world 保持子相的目标（锚点系，预分配）
    Eigen::VectorXd task_zero_;                 ///< 6 维零向量（保持子相的速度/加速度输入）
    Eigen::VectorXd ik_seed_;                   ///< 补偿时的 IK 热启动种子（上一拍解）
    bool ik_seed_valid_{false};                 ///< 种子是否有效
    int64_t start_wait_ns_{0};                  ///< 轨迹装载时刻（ns），用于「等首帧超时降级」

    /// 诊断快照（实时线程写、定时器读）
    struct StatusSample {
        bool comp_enabled{false};
        bool comp_active{false};
        bool base_state_valid{false};
        bool world_hold_active{false};
        bool frozen{false};
        double freeze_ms{0.0};
        double age_ms{0.0};
        bool ik_converged{false};
        int ik_iterations{0};
        uint32_t ik_failure_count{0};
        uint32_t limit_reject_count{0};
        uint8_t channel{0};
        Eigen::VectorXd feedforward;
        Eigen::VectorXd slow;
        double linear_accel_norm{0.0};
        double angular_accel_norm{0.0};
        Eigen::Isometry3d anchor{Eigen::Isometry3d::Identity()};
        int64_t stamp_ns{0};
        bool valid{false};
    };
    StatusSample status_snapshot_;              ///< 快照本体
    std::mutex status_mutex_;                   ///< 保护快照（实时线程只 try_lock）
    rclcpp::Publisher<robot_msgs::msg::CartTrajStatus>::SharedPtr status_pub_; ///< ~/cart_traj_status
    rclcpp::TimerBase::SharedPtr status_timer_; ///< 200 Hz wall timer（非实时线程）
    robot_msgs::msg::CartTrajStatus status_msg_; ///< 预分配的发布消息

    rclcpp::Subscription<robot_msgs::msg::CartTrajCmd>::SharedPtr cart_traj_cmd_sub_; ///< 笛卡尔轨迹指令订阅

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
