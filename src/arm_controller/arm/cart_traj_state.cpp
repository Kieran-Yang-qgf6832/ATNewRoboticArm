#include "cart_traj_state.hpp"
#include "arm_fsm_state_preamble.hpp"

CartTrajState::CartTrajState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , point(static_cast<int>(std::any_cast<FSMArmControlFactory*>(ctx)->task_dof_))
    , traj(static_cast<int>(std::any_cast<FSMArmControlFactory*>(ctx)->task_dof_), static_cast<int>(kMaxArmTrajectoryPoints))
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    joint_count_ = model_dof_from_context(ctx);
    task_dof_    = factory->task_dof_;
    joint_pos_.resize(static_cast<Eigen::Index>(joint_count_));
    torque_.resize(static_cast<Eigen::Index>(joint_count_));
    task_force_.setZero(static_cast<Eigen::Index>(task_dof_));
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);
    hold_position_.resize(joint_count_);
    gravity_.initialize(factory, joint_count_, name.c_str());
    precheck_target_.resize(static_cast<Eigen::Index>(task_dof_));
    precheck_seed_.resize(static_cast<Eigen::Index>(joint_count_));
    precheck_solution_.resize(static_cast<Eigen::Index>(joint_count_));

    // ---- 基座位姿补偿（world 锚定）----
    // 全部在构造期读取：改 YAML 必须重启控制器（C6）。两个开关默认关闭，
    // 关闭时本状态的每一行控制逻辑与改动前完全一致。
    comp_enabled_ = factory->node_->get_parameter("base_comp_enable").as_bool();
    double timeout_seconds     = 0.1;
    double extrapolation_s     = 0.005;
    double freeze_warn_s       = 0.05;
    double freeze_fault_s      = 1.0;
    factory->node_->get_parameter("base_state_timeout", timeout_seconds);
    factory->node_->get_parameter("base_comp_extrapolation_s", extrapolation_s);
    factory->node_->get_parameter("base_comp_freeze_warn_s", freeze_warn_s);
    factory->node_->get_parameter("base_comp_freeze_fault_s", freeze_fault_s);
    factory->node_->get_parameter("cart_traj_ik_iterations", ik_iterations_);
    comp_timeout_ns_      = static_cast<int64_t>(std::llround(std::max(0.0, timeout_seconds) * 1e9));
    comp_extrapolation_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, extrapolation_s) * 1e9));
    comp_freeze_warn_ns_  = static_cast<int64_t>(std::llround(std::max(0.0, freeze_warn_s) * 1e9));
    comp_freeze_fault_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, freeze_fault_s) * 1e9));
    if (ik_iterations_ <= 0) {
        ik_iterations_ = 10;
    }
    if (comp_freeze_fault_ns_ < comp_freeze_warn_ns_) {
        comp_freeze_fault_ns_ = comp_freeze_warn_ns_;
    }
    comp_pose_.setZero(static_cast<Eigen::Index>(task_dof_));
    comp_vel_.setZero(static_cast<Eigen::Index>(task_dof_));
    comp_acc_.setZero(static_cast<Eigen::Index>(task_dof_));
    hold_pose_.setZero(static_cast<Eigen::Index>(task_dof_));
    task_zero_.setZero(static_cast<Eigen::Index>(task_dof_));
    ik_seed_.setZero(static_cast<Eigen::Index>(joint_count_));
    // 诊断快照的向量在构造期定容：实时线程只写元素，不再分配。
    status_snapshot_.feedforward.setZero(static_cast<Eigen::Index>(joint_count_));
    status_snapshot_.slow.setZero(static_cast<Eigen::Index>(joint_count_));

    status_pub_   = factory->node_->create_publisher<robot_msgs::msg::CartTrajStatus>(robot_msgs::contracts::kCartTrajStatusTopicLocal, rclcpp::QoS(10));
    status_timer_ = factory->node_->create_wall_timer(std::chrono::milliseconds(5), [this]() { publish_status(); });

    RCLCPP_INFO(
        factory->node_->get_logger(),
        "cart_traj: base_comp_enable=%s (timeout %.0f ms, extrapolation %.1f ms, freeze warn/fault %.0f/%.0f ms, "
        "IK iterations %d)",
        comp_enabled_ ? "true" : "false", static_cast<double>(comp_timeout_ns_) / 1e6,
        static_cast<double>(comp_extrapolation_ns_) / 1e6, static_cast<double>(comp_freeze_warn_ns_) / 1e6,
        static_cast<double>(comp_freeze_fault_ns_) / 1e6, ik_iterations_);

    // C6：参数必须在 on_init 里 auto_declare 才能读到；构造期读一次并打出实际生效值。
    // 收敛容差决定 IK 每拍是否真正更新；通过容差只在追不上时放行，两者不能混用。
    position_convergence_tolerance_ = factory->node_->get_parameter("pos_move_convergence_tolerance").as_double();
    position_accept_tolerance_      = factory->node_->get_parameter("pos_move_tolerance").as_double();
    nullspace_weight_               = factory->node_->get_parameter("pos_move_nullspace_weight").as_double();
    precheck_sample_count_          = factory->node_->get_parameter("pos_move_precheck_samples").as_int();
    real_mode_                      = factory->node_->get_parameter("real_mode").as_bool();
    allow_constrained_traj_         = factory->node_->get_parameter("allow_constrained_traj").as_bool();
    if (!(position_convergence_tolerance_ > 0.0)) {
        position_convergence_tolerance_ = 1e-3;
    }
    if (!(position_accept_tolerance_ > 0.0)) {
        position_accept_tolerance_ = position_convergence_tolerance_;
    }
    if (position_convergence_tolerance_ > position_accept_tolerance_) {
        // 收敛判据不能比通过判据更松：否则 IK 会在目标还差很远时提前停止更新命令。
        const double configured_convergence = position_convergence_tolerance_;
        position_convergence_tolerance_     = position_accept_tolerance_;
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "pos_move_convergence_tolerance (%.3g m) > pos_move_tolerance (%.3g m); "
            "using the pass tolerance for both",
            configured_convergence, position_accept_tolerance_);
    }
    if (!(nullspace_weight_ > 0.0)) {
        nullspace_weight_ = 0.0;
    }
    // 工具 z 轴角容差：配置单位是度，内部统一用弧度。非法值退回 5°（通过）/ 1°（收敛）。
    // 两档的语义：迭代先按收敛容差走，进入即停；跑完仍未达到时再用通过容差裁决。
    const double axis_accept_deg   = factory->node_->get_parameter("pos_move_axis_tolerance_deg").as_double();
    axis_accept_tolerance_         = axis_accept_deg > 0.0 ? axis_accept_deg * kDegToRad : 5.0 * kDegToRad;
    const double axis_converge_deg = factory->node_->get_parameter("pos_move_axis_converge_tolerance_deg").as_double();
    axis_convergence_tolerance_    = axis_converge_deg > 0.0 ? axis_converge_deg * kDegToRad : kDegToRad;
    if (axis_convergence_tolerance_ > axis_accept_tolerance_) {
        // 收敛判据比通过判据还松时没有任何意义（迭代会比验收更早停），clamp 并提示。
        axis_convergence_tolerance_ = axis_accept_tolerance_;
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "pos_move_axis_converge_tolerance_deg (%.3g deg) > pos_move_axis_tolerance_deg (%.3g deg); "
            "using the pass tolerance for both",
            axis_converge_deg, axis_accept_deg);
    }
    precheck_sample_count_          = std::clamp(precheck_sample_count_, 0, kMaxPrecheckSamples);
    precheck_samples_.resize(static_cast<std::size_t>(kMaxPrecheckSamples));
    for (auto& sample : precheck_samples_) {
        sample.setZero(static_cast<Eigen::Index>(task_dof_));
    }
    posture_reference_.setZero(static_cast<Eigen::Index>(joint_count_));

    // 多路点 C3 轨迹：configure 与限位解析只在构造阶段做一次；订阅回调负责规划，
    // run() 只采样，不再分配内存。首节点（当前实测关节角）之外最多 kMaxArmTrajectoryPoints 个。
    waypoint_traj_.configure(static_cast<int>(joint_count_), static_cast<int>(kMaxArmTrajectoryPoints) + 1);
    const Eigen::VectorXd* urdf_velocity = factory->model_ != nullptr ? &factory->model_->upper_joint_vel() : nullptr;
    waypoint_max_vel_    = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_vel", 1.0, urdf_velocity);
    waypoint_max_acc_    = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_acc", 2.0, nullptr);
    waypoint_max_jerk_   = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_jerk", 10.0, nullptr);
    waypoint_pos_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_vel_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_acc_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_jerk_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_duration_pub_ = factory->node_->create_publisher<std_msgs::msg::Float64>("arm_waypoints_duration", rclcpp::QoS(10));

    RCLCPP_INFO(
        factory->node_->get_logger(),
        "cart constraint: position converge=%.3g m / pass=%.3g m, axis pass=%.3g deg (converge %.3g deg), "
        "nullspace_weight=%.3g, precheck_samples=%d (max %d), real_mode=%s, allow_constrained_traj=%s",
        position_convergence_tolerance_, position_accept_tolerance_, axis_accept_tolerance_ / kDegToRad,
        axis_convergence_tolerance_ / kDegToRad, nullspace_weight_, precheck_sample_count_, kMaxPrecheckSamples,
        real_mode_ ? "true" : "false",
        allow_constrained_traj_ ? "true" : "false (position-constrained trajectories disabled)");

    cart_traj_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::CartTrajCmd>(
        robot_msgs::contracts::kArmCartTrajTopic, rclcpp::QoS(10), [this](const robot_msgs::msg::CartTrajCmd& msg) {
            // HOLD 相也接受新轨迹：world 保持期间收到下一条目标即重新锚定并执行。
            if (state != TrajPhase::STOP && state != TrajPhase::HOLD) {
                RCLCPP_WARN(
                    factory->node_->get_logger(), "cart_traj: 轨迹正在执行中（阶段=%d），忽略新到的 %zu 点轨迹",
                    static_cast<int>(state), msg.position.size());
                return;
            }
            // 首点 rebase（ADR 1007）：用锁存的保持命令而不是实测关节角。实测与命令
            // 之间的跟踪误差若被当作轨迹起点，会在第一个控制周期被 IK 吃掉，等效起步
            // 速度脉冲；hold_position_ 与当前下发命令连续，第一周期没有跳变。
            Eigen::VectorXd seed = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(joint_count_));
            for (std::size_t i = 0; i < joint_count_ && i < hold_position_.size(); ++i) {
                seed(static_cast<Eigen::Index>(i)) = hold_position_[i];
            }
            Eigen::VectorXd task_point = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(task_dof_));
            std::string why;
            if (!load_task_trajectory_from_message(
                    *factory->task_map_, seed, msg.position, msg.seconds, &traj, &task_point, &why)) {
                RCLCPP_ERROR(factory->node_->get_logger(), "cart_traj: 轨迹装载失败：%s", why.c_str());
                return;
            }
            const bool position_only  = msg.mode == robot_msgs::msg::CartTrajCmd::MODE_POSITION_ONLY;
            const bool tool_axis_only = msg.mode == robot_msgs::msg::CartTrajCmd::MODE_POSITION_AND_TOOL_AXIS;
            const bool constrained    = position_only || tool_axis_only;

            // 位置约束类轨迹（纯位置 3 维与位置 + 工具轴 5 维）的零空间行为与实机不同，
            // 由 allow_constrained_traj 显式控制；默认关闭时在下发前拒绝，而不是悄悄执行。
            // 交给 run() 返回 false，由 update() 统一裁决回 idel。
            reject_constrained_traj_ = constrained && !allow_constrained_traj_;

            if (position_only) {
                pose_mode_ = PoseMode::kPositionOnly;
            } else if (tool_axis_only) {
                pose_mode_ = PoseMode::kPositionAndToolAxis;
            } else {
                pose_mode_ = PoseMode::kFullPose;
            }
            factory->task_map_->set_pose_mode(pose_mode_);

            // 位置**通过**容差由消息按轨迹下发：收敛判据仍是 pos_move_convergence_tolerance，
            // 跑完未收敛时用它裁决「停在最近可达位姿算不算成功」。0 / 非法值 = 用全局通过容差。
            double position_pass = msg.position_pass_tolerance;
            if (!std::isfinite(position_pass) || position_pass < 0.0) {
                position_pass = 0.0;
            } else if (position_pass > kMaxPositionPassTolerance) {
                RCLCPP_WARN(
                    factory->node_->get_logger(),
                    "CartTrajCmd.position_pass_tolerance=%.3f m exceeds the %.1f m limit; clamped", position_pass,
                    kMaxPositionPassTolerance);
                position_pass = kMaxPositionPassTolerance;
            }
            position_accept_tolerance_override_ = constrained ? position_pass : 0.0;

            // 分离判据只在位置约束类轨迹启用；6 维位姿用默认混合范数。
            // 收敛与通过容差由 SolveOptions 的字段名显式区分，不再靠参数位置。
            SolveOptions options;
            if (constrained) {
                options.position_convergence_tolerance = position_convergence_tolerance_;
                options.position_accept_tolerance =
                    std::max(position_accept_tolerance_override_ > 0.0 ? position_accept_tolerance_override_
                                                                      : position_accept_tolerance_,
                             position_convergence_tolerance_);
                options.axis_convergence_tolerance = tool_axis_only ? axis_convergence_tolerance_ : 0.0;
                options.axis_accept_tolerance      = tool_axis_only ? axis_accept_tolerance_ : 0.0;
                options.nullspace_weight           = nullspace_weight_;
            }
            factory->arm_solve_->set_solve_options(options);

            // 可达性预检使用已经投影到任务空间的终点。
            precheck_target_ = traj.back().pos;

            // 位置约束类轨迹的绝对目标可能离起点很远，采样也在投影后的任务空间做。
            precheck_count_ = 0;
            if (constrained && precheck_sample_count_ > 0 && traj.size() >= 2) {
                const Eigen::VectorXd& first = traj.front().pos;
                const Eigen::VectorXd& last  = traj.back().pos;
                for (int i = 0; i < precheck_sample_count_; ++i) {
                    const double s = static_cast<double>(i + 1) / (precheck_sample_count_ + 1);
                    precheck_samples_[static_cast<std::size_t>(i)] = first + s * (last - first);
                }
                precheck_count_ = precheck_sample_count_;
            }
            precheck_pending_ = true;

            // 启动推迟到 run()：补偿开启时要先等第一帧基座样本并建立 world 锚点，
            // 锚点与轨迹时钟必须同一拍建立，否则首点目标会带一个基座位移的偏差。
            RCLCPP_INFO(
                factory->node_->get_logger(), "cart_traj: 收到轨迹 %zu 点 / %.2f s（mode=%u，补偿%s）",
                msg.position.size(), msg.seconds.empty() ? 0.0 : static_cast<double>(msg.seconds.back()),
                static_cast<unsigned>(msg.mode), comp_enabled_ ? "开启" : "关闭");
            start_pending_ = true;
            start_wait_ns_ = factory->node_->get_clock()->now().nanoseconds();
            state          = TrajPhase::MOVING;
        });

    waypoint_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::WaypointTrajCmd>(
        "arm_cart_waypoints", rclcpp::QoS(10),
        [this](const robot_msgs::msg::WaypointTrajCmd& msg) { on_waypoint_command(msg); });
}

bool CartTrajState::check_target_reachable(const Eigen::VectorXd& target, double* residual) {
    if (factory == nullptr || factory->arm_solve_ == nullptr || residual == nullptr) {
        return false;
    }

    // 用当前实测关节角作初值：终点通常离当前位姿不远，这个初值比零位形好得多。
    for (std::size_t i = 0; i < joint_count_; ++i) {
        precheck_seed_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    precheck_solution_ = precheck_seed_;
    if (!factory->arm_solve_->inverse_kinematic(target, &precheck_solution_) || !precheck_solution_.allFinite()) {
        *residual = factory->arm_solve_->last_ik_error_norm();
        return false;
    }

    *residual = 0.0;
    return true;
}

void CartTrajState::on_waypoint_command(const robot_msgs::msg::WaypointTrajCmd& msg) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->arm_solve_ == nullptr
        || (state != TrajPhase::STOP && state != TrajPhase::HOLD)) {
        return;
    }

    const auto& logger          = factory->node_->get_logger();
    const auto publish_duration = [this](double seconds) {
        if (!waypoint_duration_pub_) {
            return;
        }
        std_msgs::msg::Float64 message;
        message.data = seconds;
        waypoint_duration_pub_->publish(message);
    };

    if (msg.space != robot_msgs::msg::WaypointTrajCmd::SPACE_CARTESIAN) {
        RCLCPP_ERROR(logger, "arm_cart_waypoints expects space=SPACE_CARTESIAN(1), got %u; ignored", static_cast<unsigned>(msg.space));
        return;
    }

    // 实机 5 自由度、位置约束类轨迹未在真机验证：由 allow_constrained_traj 显式控制。
    if (!allow_constrained_traj_) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(
            logger, "Cartesian waypoint trajectory REJECTED before any motion: allow_constrained_traj=false "
                    "(5-DOF hardware, not validated)");
        publish_duration(0.0);
        return;
    }

    const std::size_t user_count = msg.waypoints.size();
    if (user_count < 1 || user_count > static_cast<std::size_t>(kMaxArmTrajectoryPoints)) {
        RCLCPP_ERROR(logger, "Cartesian waypoint trajectory expects 1..%d waypoints, got %zu; ignored", kMaxArmTrajectoryPoints, user_count);
        return;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        const auto& waypoint = msg.waypoints[i];
        if (waypoint.pos.size() != kCartesianWaypointDim) {
            RCLCPP_ERROR(
                logger, "Cartesian waypoint %zu has %zu values, expected %zu ([x,y,z,qx,qy,qz,qw]); ignored", i + 1, waypoint.pos.size(),
                kCartesianWaypointDim);
            return;
        }
        for (const float value : waypoint.pos) {
            if (!std::isfinite(value)) {
                RCLCPP_ERROR(logger, "Cartesian waypoint %zu contains a non-finite value; ignored", i + 1);
                return;
            }
        }
    }

    // 6 维完整位姿逆解：清掉可能残留的位置约束模式与零空间偏好。
    pose_mode_ = PoseMode::kFullPose;
    factory->task_map_->set_pose_mode(pose_mode_);
    factory->arm_solve_->set_solve_options(SolveOptions{});

    const auto odo               = static_cast<Eigen::Index>(joint_count_);
    const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
    const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
    const bool have_limits       = lower.size() == odo && upper.size() == odo;

    // 起点必须是合法状态：仿真若在控制器激活前跌落/撞限位，实测关节可能已经越界。
    // 此时逆解种子和首节点都不可信，直接拒绝而不是让规划器带病规划。
    if (have_limits) {
        for (Eigen::Index j = 0; j < odo; ++j) {
            const double measured = factory->state_[static_cast<std::size_t>(j)].position;
            if (measured < lower(j) - 1e-6 || measured > upper(j) + 1e-6) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger,
                    "Cartesian waypoint trajectory REJECTED: measured joint%ld = %.6f rad is outside the model limit "
                    "[%.6f, %.6f]; reset the arm before planning",
                    static_cast<long>(j + 1), measured, lower(j), upper(j));
                publish_duration(0.0);
                return;
            }
        }
    }

    std::vector<Eigen::VectorXd> joint_waypoints(user_count, Eigen::VectorXd::Zero(odo));
    // 首点 rebase（ADR 1007）：逆解种子也从锁存的保持命令出发，与 nodes[0] 一致。
    Eigen::VectorXd seed(odo);
    for (Eigen::Index i = 0; i < odo; ++i) {
        seed(i) = hold_position_[static_cast<std::size_t>(i)];
    }

    Eigen::VectorXd pose   = Eigen::VectorXd::Zero(6);
    Eigen::VectorXd target = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(task_dof_));
    Eigen::VectorXd rotation(3);
    try {
        for (std::size_t i = 0; i < user_count; ++i) {
            const auto& values = msg.waypoints[i].pos;
            pose(0)            = values[0];
            pose(1)            = values[1];
            pose(2)            = values[2];
            if (!quaternion_to_rotation_vector(values[3], values[4], values[5], values[6], &rotation)) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(logger, "Cartesian waypoint trajectory: waypoint %zu has an invalid quaternion; rejected", i + 1);
                publish_duration(0.0);
                return;
            }
            pose(3) = rotation(0);
            pose(4) = rotation(1);
            pose(5) = rotation(2);
            if (static_cast<std::size_t>(task_dof_) < 6) {
                // 四轴任务空间不控姿态：保持当前末端姿态（工具 -x 指向），路点里的
                // 四元数只作为 6 维消息契约的占位，不参与目标生成。
                const Eigen::AngleAxisd current_rotation(factory->model_->forward_kinematics(seed).linear());
                pose.segment<3>(3) = current_rotation.angle() * current_rotation.axis();
            }
            // 按当前任务映射投影：6dof 原样拷贝 6 维，4dof 取 [x,z] + 工具 -x 指向，
            // 不能直接把 6 维旋转向量写进 4 维 target（会越界）。
            if (!factory->task_map_->target_from_pose(seed, pose, &target)) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger, "Cartesian waypoint trajectory: waypoint %zu cannot be projected into the task space; rejected",
                    i + 1);
                publish_duration(0.0);
                return;
            }

            Eigen::VectorXd solution = seed;
            if (!factory->arm_solve_->inverse_kinematic(target, &solution) || solution.size() != odo || !solution.allFinite()) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger,
                    "Cartesian waypoint trajectory: inverse kinematics failed at waypoint %zu (ik_err=%.3e); rejected before any motion",
                    i + 1, factory->arm_solve_->last_ik_error_norm());
                publish_duration(0.0);
                return;
            }
            if (have_limits) {
                for (Eigen::Index j = 0; j < odo; ++j) {
                    const double q = solution(j);
                    if (q < lower(j) - 1e-9 || q > upper(j) + 1e-9) {
                        waypoint_plan_failed_ = true;
                        RCLCPP_ERROR(
                            logger,
                            "Cartesian waypoint trajectory: waypoint %zu solves outside joint limits on joint%ld (%.6f rad, limits "
                            "[%.6f, %.6f]); rejected",
                            i + 1, static_cast<long>(j + 1), q, lower(j), upper(j));
                        publish_duration(0.0);
                        return;
                    }
                }
            }
            joint_waypoints[i] = solution;
            seed               = solution;
            // 逐点打印逆解，便于排查「路点不一致/分支跳变」导致的规划过冲（O16 的调试入口）。
            std::ostringstream solution_text;
            for (Eigen::Index j = 0; j < solution.size(); ++j) {
                if (j > 0) {
                    solution_text << ", ";
                }
                solution_text << solution(j);
            }
            RCLCPP_INFO(
                logger, "Cartesian waypoint %zu/%zu IK: [%s]", i + 1, user_count, solution_text.str().c_str());
        }
    } catch (const std::exception& error) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(logger, "Cartesian waypoint trajectory: inverse kinematics threw: %s; rejected", error.what());
        publish_duration(0.0);
        return;
    }

    // 首节点自动补锁存的保持命令（ADR 1007）：与当前下发命令连续，避免
    // 「保持命令 → 实测起点」的起步跳变。
    std::vector<Eigen::VectorXd> nodes(user_count + 1, Eigen::VectorXd::Zero(odo));
    for (Eigen::Index i = 0; i < odo; ++i) {
        nodes[0](i) = hold_position_[static_cast<std::size_t>(i)];
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        nodes[i + 1] = joint_waypoints[i];
    }

    const WaypointTrajectory::Limits limits{waypoint_max_vel_, waypoint_max_acc_, waypoint_max_jerk_};
    std::string error;
    if (!waypoint_traj_.plan(nodes, limits, msg.total_duration, lower, upper, &error)) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(logger, "Cartesian waypoint trajectory planning failed: %s", error.c_str());
        publish_duration(0.0);
        return;
    }

    publish_duration(waypoint_traj_.duration());
    // 多路点是关节空间 C3 规划，不做基座补偿：清掉可能挂起的锚定请求与前馈通道，
    // 避免「等锚定的笛卡尔轨迹」和「正在跑的关节轨迹」同时存在。
    start_pending_ = false;
    comp_active_   = false;
    traj.stop();
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    traj_start_time_ = factory->node_->get_clock()->now();
    waypoint_active_ = true;
    state            = TrajPhase::MOVING;
}

bool CartTrajState::run_waypoint_motion(const rclcpp::Time& time) {
    // 多路点是关节空间 C3 规划，本轮不做基座位姿补偿：明确对外报告 comp_active=false。
    // 不这样做，任务层会沿用上一条流式轨迹留下的「补偿中」，用 world 系判据去验收一条
    // 按基座系执行的轨迹，结果必然判失败。
    cache_status(time, false, false, false, 0.0, false, 0);

    const auto dof       = static_cast<Eigen::Index>(joint_count_);
    const double elapsed = (time - traj_start_time_).seconds();
    if (!waypoint_traj_.sample(elapsed, &waypoint_pos_, &waypoint_vel_, &waypoint_acc_, &waypoint_jerk_)
        || waypoint_pos_.size() != dof || waypoint_vel_.size() != dof || waypoint_acc_.size() != dof || !waypoint_pos_.allFinite()
        || !waypoint_vel_.allFinite() || !waypoint_acc_.allFinite()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory sampling");
        return false;
    }

    try {
        if (!factory->model_->inverse_dynamic(waypoint_pos_, waypoint_vel_, waypoint_acc_, &torque_) || torque_.size() != dof
            || !accumulate_payload_torque(factory, waypoint_pos_, waypoint_vel_, waypoint_acc_, &torque_)
            || !torque_.allFinite()) {
            waypoint_active_ = false;
            state            = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("waypoint trajectory inverse dynamics");
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal, "waypoint trajectory inverse dynamics failed: %s",
            error.what());
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory inverse dynamics");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index    = static_cast<Eigen::Index>(i);
        auto& command       = factory->command_[i];
        command.position    = static_cast<float>(waypoint_pos_(index));
        command.velocity    = static_cast<float>(waypoint_vel_(index));
        command.torque      = static_cast<float>(torque_(index));
        command.kp          = default_kp_[i];
        command.kd          = default_kd_[i];
        command.ki          = 0.0f;
    }

    if (elapsed >= waypoint_traj_.duration()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
        latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
    }
    return true;
}

bool CartTrajState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || default_kp_.size() != joint_count_ || default_kd_.size() != joint_count_) {
        return false;
    }

    state = TrajPhase::STOP;
    traj.stop();
    // 多路点轨迹不跨状态保留：清标志后 waypoint_traj_ 不会被采样。
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    // 补偿状态不跨状态保留：锚点、冻结时长、计数全部归零，下一次轨迹重新锚定。
    start_pending_      = false;
    comp_active_        = false;
    compensator_.reset();
    freeze_offset_ns_   = 0;
    frozen_since_ns_    = 0;
    ik_failure_count_   = 0;
    limit_reject_count_ = 0;
    ik_seed_valid_      = false;
    hold_pose_.setZero();
    last_base_ = BaseMotionSample{};
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    // 从任何状态切入都恢复 6 维默认模式，避免上一条位置约束轨迹的映射设置
    // 泄露到别的也用 IK 的状态。新轨迹的 mode 会由订阅回调重新设置。
    pose_mode_ = PoseMode::kFullPose;
    factory->task_map_->set_pose_mode(pose_mode_);
    factory->arm_solve_->set_solve_options(SolveOptions{});
    factory->arm_solve_->clear_posture_reference();
    // 进入时锁存一次当前位置。保持命令必须基于固定目标：若每个周期重新读取实测值，
    // 位置误差恒为 0，kp 再大也不产生恢复力，机械臂会在重力下缓慢坠落。
    latch_joint_position(factory, joint_count_, &hold_position_);
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    return true;
}

bool CartTrajState::exit(const std::string& next_state) {
    (void)next_state;
    traj.stop();
    state                 = TrajPhase::STOP;
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    // 补偿的现场全部清掉；迭代上限是求解器实例状态，不恢复会压到别的状态。
    start_pending_      = false;
    comp_active_        = false;
    compensator_.reset();
    freeze_offset_ns_   = 0;
    frozen_since_ns_    = 0;
    ik_seed_valid_      = false;
    if (factory != nullptr) {
        if (factory->arm_solve_ != nullptr) {
            factory->arm_solve_->set_iteration_limit(0);
        }
        for (auto& value : factory->base_ff_torque_) {
            value = 0.0f;
        }
        factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    }
    // 清掉未消费的预检请求：否则下一次进入本状态时会用到旧轨迹的途经点做预检。
    precheck_pending_        = false;
    precheck_count_          = 0;
    reject_constrained_traj_ = false;
    pose_mode_               = PoseMode::kFullPose;
    factory->task_map_->set_pose_mode(pose_mode_);
    factory->arm_solve_->set_solve_options(SolveOptions{});
    factory->arm_solve_->clear_posture_reference();
    return true;
}

const std::string& CartTrajState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty() || factory->exp_state_name == fsm_name_) {
        return fsm_name_;
    }
    // 运动中允许被 idel 打断：exit() 会停掉轨迹，IDELState::enter() 再锁存当前位姿并
    // 保持——这就是「停止」的语义（tasks 的 joint_console stop 依赖它）。
    // 其余目标仍要求轨迹走完（STOP）才切换，避免中途直接跳进另一条轨迹。
    // HOLD 相也允许切走：world 保持没有完成语义，等到 exp_state 改变才退出会卡住序列。
    if (state != TrajPhase::MOVING || factory->exp_state_name == kIdelStateName) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool CartTrajState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    if (waypoint_plan_failed_) {
        // 规划失败由 update() 统一切回 idel；这里只清标志并报告故障阶段。
        waypoint_plan_failed_ = false;
        state                 = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory planning");
        return false;
    }

    if (state == TrajPhase::STOP) {
        write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
        return true;
    }

    if (waypoint_active_) {
        return run_waypoint_motion(time);
    }

    // 位置约束类轨迹（纯位置 / 位置 + 工具轴）：在下发任何运动指令之前拒绝。
    // 返回 false 交给 ArmController::update() 统一裁决（写保持命令 + 切回 idel），
    // 与逆解失败走同一条失效安全路径。
    if (reject_constrained_traj_) {
        reject_constrained_traj_ = false;
        state                    = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("position-constrained trajectory rejected (allow_constrained_traj=false)");
        RCLCPP_ERROR(
            factory->node_->get_logger(), "position-constrained trajectory REJECTED before any motion: "
                                          "allow_constrained_traj=false (5-DOF hardware, not validated)");
        return false;
    }

    // 下发前可达性预检（docs/bugs.md O2）：在**下发任何运动指令之前**确认整条轨迹可达。
    // 不做这一步时，手臂会先沿轨迹一路走到工作空间边界（实测末端走约 0.40 m），
    // 再因逆解失败中止——那时运动已经发生，安全语义上已经晚了。
    if (precheck_pending_) {
        precheck_pending_ = false;

        // 每条轨迹只设一次：参考位形取轨迹开始时的实测关节角，跨所有控制周期复用。
        // 若跟着每周期重置，偏好就退化成「偏好当前位形」，抑制不了累积姿态漂移。
        if (pose_mode_ == PoseMode::kPositionOnly || pose_mode_ == PoseMode::kPositionAndToolAxis) {
            for (std::size_t i = 0; i < joint_count_; ++i) {
                posture_reference_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
            }
            factory->arm_solve_->set_posture_reference(posture_reference_);
        } else {
            factory->arm_solve_->clear_posture_reference();
        }

        // 6 维轨迹只查终点；位置约束类轨迹再查若干等分中间点。预检沿用与执行相同的
        // 映射模式与容差，否则「终点可达」的结论会是另一种任务空间的结论。
        double residual = 0.0;
        bool reachable  = check_target_reachable(precheck_target_, &residual);
        // 只记录**终点**的解算状态：中间采样点的结果会在循环里覆盖 last_ik_*，
        // 用它们判断「是否靠放宽容差通过」会拿到最后一个采样点的结论。
        const bool relaxed_axis     = factory->arm_solve_->last_ik_used_relaxed_axis();
        const bool relaxed_position = factory->arm_solve_->last_ik_used_relaxed_position();
        const double relaxed_axis_deg    = factory->arm_solve_->last_ik_axis_error_norm() / kDegToRad;
        const double relaxed_position_m  = factory->arm_solve_->last_ik_position_error_norm();
        // 位置通过容差 0 表示用全局值；日志里统一打印实际生效值。
        const double position_accept_m =
            std::max(position_accept_tolerance_override_ > 0.0 ? position_accept_tolerance_override_ : position_accept_tolerance_,
                     position_convergence_tolerance_);
        for (int i = 0; reachable && i < precheck_count_; ++i) {
            reachable = check_target_reachable(precheck_samples_[static_cast<std::size_t>(i)], &residual);
        }
        if (!reachable && comp_enabled_) {
            // 补偿开启时预检降级为告警：目标随基座漂移后这条结论会过期，
            // 不可达改由运行期的冻结退化兜底，而不是在下发前拒绝整条轨迹。
            RCLCPP_WARN(
                factory->node_->get_logger(),
                "base_comp: reachability pre-check failed (residual %.6f); continuing — an unreachable target will "
                "freeze the trajectory at run time",
                residual);
        } else if (!reachable) {
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Cartesian target reachability pre-check");

            // 残余与判据的单位随模式变化：6 维是「米+弧度」混合范数，position-only 是
            // 纯位置米数，position-and-axis 是位置（米）+ 工具 z 轴角（度）两项。
            // 日志里必须写清楚（docs/bugs.md 的教训）。
            const bool position_only  = pose_mode_ == PoseMode::kPositionOnly;
            const bool tool_axis_only = pose_mode_ == PoseMode::kPositionAndToolAxis;
            const bool unreachable    = factory->arm_solve_->last_ik_result() == IKSolver::SolveResult::Unreachable;
            if (tool_axis_only) {
                // 分离判据下分别报位置与工具轴残余，避免把两项混在一个范数里看不出是哪一项不可达。
                const double position_residual = factory->arm_solve_->last_ik_position_error_norm();
                const double axis_residual_deg = factory->arm_solve_->last_ik_axis_error_norm() / kDegToRad;
                if (unreachable) {
                    RCLCPP_ERROR(
                        factory->node_->get_logger(),
                        "Cartesian trajectory REJECTED before any motion: the target is UNREACHABLE — the nearest "
                        "reachable pose is still %.6f m away in position and %.3f deg away in tool-axis direction "
                        "(position converge %.1e m / pass %.1e m, axis converge %.3g deg / pass %.3g deg). "
                        "Fix the target, not the solver.",
                        position_residual, axis_residual_deg, position_convergence_tolerance_, position_accept_m,
                        axis_convergence_tolerance_ / kDegToRad, axis_accept_tolerance_ / kDegToRad);
                } else {
                    RCLCPP_ERROR(
                        factory->node_->get_logger(),
                        "Cartesian trajectory REJECTED before any motion: inverse kinematics failed numerically "
                        "(residual %.6f m in position, %.3f deg in tool-axis direction); reachability is unknown.",
                        position_residual, axis_residual_deg);
                }
            } else {
                const char* unit       = position_only ? "m (position only)" : "mixed m+rad (6-D pose)";
                const double convergence =
                    position_only ? position_convergence_tolerance_ : IKSolver::tuning().tolerance;
                if (unreachable) {
                    // 这是「目标不可达」，不是「求解器坏了」：报出最近可达位姿离终点还有多远，
                    // 让操作者知道该改目标，而不是去查逆解器。
                    if (position_only) {
                        RCLCPP_ERROR(
                            factory->node_->get_logger(),
                            "Cartesian trajectory REJECTED before any motion: the target is UNREACHABLE — the nearest "
                            "reachable pose is still %.6f m away from it (position converge %.1e m / pass %.1e m). "
                            "Without this pre-check the arm would have walked to the edge of its workspace and only then "
                            "aborted. Fix the target, not the solver.",
                            residual, convergence, position_accept_m);
                    } else {
                        RCLCPP_ERROR(
                            factory->node_->get_logger(),
                            "Cartesian trajectory REJECTED before any motion: the target is UNREACHABLE — the nearest reachable "
                            "pose is still %.6f %s away from it (IK tolerance is %.1e %s). Without this pre-check the arm would "
                            "have walked to the edge of its workspace and only then aborted. Fix the target, not the solver.",
                            residual, unit, convergence, unit);
                    }
                } else {
                    RCLCPP_ERROR(
                        factory->node_->get_logger(),
                        "Cartesian trajectory REJECTED before any motion: inverse kinematics failed numerically "
                        "(residual %.6f %s); reachability is unknown.",
                        residual, unit);
                }
            }
            return false;
        }
        if (relaxed_position) {
            // 预检通过，但终点只是靠位置通过容差成立：收敛判据其实达不到，臂会停在
            // 最近可达位姿。必须打出来，否则「预检没报错」会被误读成「精确到位」。
            RCLCPP_WARN(
                factory->node_->get_logger(),
                "target accepted with the relaxed position pass tolerance: nearest reachable pose is %.4f m away "
                "(converge %.1e m, pass %.1e m); the arm will stop short",
                relaxed_position_m, position_convergence_tolerance_, position_accept_m);
        }
        if (pose_mode_ == PoseMode::kPositionAndToolAxis && relaxed_axis) {
            // 预检通过，但终点只是靠放宽的通过容差成立：1° 收敛判据其实达不到。
            // 必须打出来，否则「预检没报错」会被误读成「工具轴精确对齐」。
            RCLCPP_WARN(
                factory->node_->get_logger(),
                "5D target accepted with the relaxed tool-axis tolerance: nearest reachable axis error %.3f deg "
                "(convergence target %.3g deg, pass tolerance %.3g deg); the tool will NOT be exactly aligned",
                relaxed_axis_deg, axis_convergence_tolerance_ / kDegToRad, axis_accept_tolerance_ / kDegToRad);
        }
    }

    // 补偿开启时先等第一帧基座样本并建立 world 锚点；锚点与轨迹时钟同一拍建立，
    // 否则首点目标会带一个「装载到锚定」之间的基座位移偏差。
    if (start_pending_) {
        if (!begin_motion(time)) {
            return true;
        }
        start_pending_ = false;
    }

    // world 保持子相：轨迹已走完，继续用同一锚点把末端钉在 world。
    if (state == TrajPhase::HOLD) {
        return run_world_hold(time);
    }

    BaseMotionSample base_sample;
    int64_t base_age_ns = 0;
    if (comp_active_) {
        if (!fetch_base_sample(time, &base_sample, &base_age_ns)) {
            // 断流：冻结轨迹时间轴（不推进），保持上一拍参考；超过阈值由 freeze_command 报故障。
            if (!freeze_command(time)) {
                set_fault_stage("base motion state unavailable (frozen too long)");
                return false;
            }
            return true;
        }
    }

    // 冻结过的时长整体后移轨迹时钟：冻结期间参考停住，恢复后从停住处继续。
    // 本拍先算出「如果本拍成功」应提交的偏移，只有真正跑完才提交（commit_freeze）——
    // IK 失败会与基座样本可用交替出现，若在取到样本时就清冻结，冻结计时每拍归零，
    // 「冻结超过故障阈值切 idel」永远触发不了。
    int64_t effective_offset_ns = freeze_offset_ns_;
    if (frozen_since_ns_ != 0) {
        effective_offset_ns += std::max<int64_t>(0, time.nanoseconds() - frozen_since_ns_);
    }
    const rclcpp::Time traj_time = time - rclcpp::Duration(std::chrono::nanoseconds(effective_offset_ns));
    traj.update(traj_time, point);
    if (point.pos.size() != static_cast<Eigen::Index>(task_dof_) || point.vel.size() != static_cast<Eigen::Index>(task_dof_)
        || point.acc.size() != static_cast<Eigen::Index>(task_dof_) || !point.pos.allFinite() || !point.vel.allFinite()
        || !point.acc.allFinite()) {
        state = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("Cartesian trajectory sampling");
        return false;
    }

    // 补偿后的任务参考：补偿关闭时就是规划点本身。
    const Eigen::VectorXd* target_pose = &point.pos;
    const Eigen::VectorXd* target_vel  = &point.vel;
    const Eigen::VectorXd* target_acc  = &point.acc;
    if (comp_active_) {
        if (!compensator_.compensate(point.pos, point.vel, point.acc, base_sample, &comp_pose_, &comp_vel_, &comp_acc_)) {
            if (!freeze_command(time)) {
                set_fault_stage("base compensation produced a non-finite reference");
                return false;
            }
            return true;
        }
        // 位姿、速度、加速度必须成套替换：inverse_dynamic 会用后两者经 J⁻¹ 映射出
        // 关节速度/加速度再算 RNEA，只补位姿等于让逆动力学前馈算错。
        target_pose = &comp_pose_;
        target_vel  = &comp_vel_;
        target_acc  = &comp_acc_;
    }

    // 逆解初值：补偿开启或位置约束类轨迹用**上一拍解**热启动。
    // 用实测角作种子有两类隐患：补偿时 PD 滞后超出收敛域；位置约束轨迹在
    // 奇异点附近跳 IK 分支（joint3/joint4 超限）。两者都靠热启动规避。
    const bool warm_start =
        comp_active_ || pose_mode_ == PoseMode::kPositionOnly || pose_mode_ == PoseMode::kPositionAndToolAxis;
    if (warm_start && ik_seed_valid_ && ik_seed_.size() == static_cast<Eigen::Index>(joint_count_)) {
        joint_pos_ = ik_seed_;
    } else {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
    }

    try {
        if (!factory->arm_solve_->inverse_kinematic(*target_pose, &joint_pos_)
            || joint_pos_.size() != static_cast<Eigen::Index>(joint_count_) || !joint_pos_.allFinite()) {
            if (comp_active_) {
                // 补偿开启时不中止整段轨迹：冻结在最后一个有效 world 参考并计数，
                // 超过阈值时由 freeze_command 转成可恢复故障（切 idel）。
                ++ik_failure_count_;
                RCLCPP_WARN_THROTTLE(
                    factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal,
                    "cart_traj: 位姿补偿后逆解失败（残余 %.4f m，iters=%d），冻结在上一拍参考（累计 %u 拍）",
                    factory->arm_solve_->last_ik_error_norm(), factory->arm_solve_->last_ik_iterations(), ik_failure_count_);
                if (!freeze_command(time)) {
                    set_fault_stage("Cartesian trajectory inverse kinematics (frozen too long)");
                    return false;
                }
                return true;
            }
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Cartesian trajectory inverse kinematics");
            if (joint_count_ == 6) {
                // 打印「目标」与「当前实测关节角的正解」以及二者的任务空间误差范数，
                // 用于区分「目标不可达」与「迭代不收敛」。
                Eigen::VectorXd seed_joints(6);
                for (std::size_t i = 0; i < 6; ++i) {
                    seed_joints(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
                }
                Eigen::VectorXd measured_task(6);
                double error_norm = -1.0;
                if (factory->arm_solve_->forward_kinematic(seed_joints, &measured_task)) {
                    Eigen::VectorXd task_error(6);
                    if (factory->task_map_->error_map(point.pos, measured_task, &task_error)) {
                        error_norm = task_error.norm();
                    }
                }
                RCLCPP_WARN_THROTTLE(
                    factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal,
                    "Cartesian IK failed at t=%.3f s: %s, ik_err=%.3e (iters=%d), tracking_err=%.6f\n"
                    "  target (9dp) = [%.9f, %.9f, %.9f, %.9f, %.9f, %.9f]\n"
                    "  seed   (9dp) = [%.9f, %.9f, %.9f, %.9f, %.9f, %.9f]\n"
                    "  fk(seed)     = [%.4f %.4f %.4f | %.4f %.4f %.4f]",
                    (time - traj_start_time_).seconds(),
                    factory->arm_solve_->last_ik_result() == IKSolver::SolveResult::Unreachable
                        ? "target is UNREACHABLE (iteration stalled at the edge of the reachable set)"
                        : "solver failed numerically (reachability unknown)",
                    factory->arm_solve_->last_ik_error_norm(), factory->arm_solve_->last_ik_iterations(), error_norm, point.pos(0),
                    point.pos(1), point.pos(2), point.pos(3), point.pos(4), point.pos(5), seed_joints(0), seed_joints(1), seed_joints(2),
                    seed_joints(3), seed_joints(4), seed_joints(5), measured_task(0), measured_task(1), measured_task(2), measured_task(3),
                    measured_task(4), measured_task(5));
            }
            return false;
        }
        // 收敛成功：把本拍解留作下一拍的逆解种子（补偿或位置约束轨迹）。
        if (warm_start) {
            ik_seed_ = joint_pos_;
            ik_seed_valid_ = true;
        }
        // 补偿开启时限位是硬约束：解超限说明物理上已无法继续在 world 里保持该点，
        // 继续追只会把关节顶到硬限位，因此与 IK 失败走同一条冻结退化路径。
        if (comp_active_) {
            const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
            const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
            if (lower.size() == static_cast<Eigen::Index>(joint_count_)
                && upper.size() == static_cast<Eigen::Index>(joint_count_)) {
                for (std::size_t i = 0; i < joint_count_; ++i) {
                    const auto index = static_cast<Eigen::Index>(i);
                    if (joint_pos_(index) < lower(index) - kCartJointLimitSlack
                        || joint_pos_(index) > upper(index) + kCartJointLimitSlack) {
                        ++limit_reject_count_;
                        RCLCPP_WARN_THROTTLE(
                            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal,
                            "cart_traj: 补偿后 joint%zu 解出 %.4f rad，超出模型限位 [%.4f, %.4f]，冻结在上一拍参考"
                            "（累计 %u 拍）",
                            i + 1, joint_pos_(index), lower(index), upper(index), limit_reject_count_);
                        if (!freeze_command(time)) {
                            set_fault_stage("compensated solution outside joint limits (frozen too long)");
                            return false;
                        }
                        return true;
                    }
                }
            }
        }
        if (!factory->arm_solve_->inverse_dynamic(joint_pos_, *target_vel, *target_acc, task_force_, &torque_)
            || torque_.size() != static_cast<Eigen::Index>(joint_count_) || !torque_.allFinite()) {
            if (comp_active_) {
                if (!freeze_command(time)) {
                    set_fault_stage("Cartesian trajectory inverse dynamics (frozen too long)");
                    return false;
                }
                return true;
            }
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Cartesian trajectory inverse dynamics");
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal, "Cartesian trajectory solve failed: %s", error.what());
        if (comp_active_) {
            ++ik_failure_count_;
            if (!freeze_command(time)) {
                set_fault_stage("Cartesian trajectory solve threw (frozen too long)");
                return false;
            }
            return true;
        }
        state = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("Cartesian trajectory solve threw");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(joint_pos_(index));
        command.velocity = 0.0f;
        command.torque   = static_cast<float>(torque_(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
        // 冻结要保持在「本拍刚下发的参考」上，不能是进入状态时的旧值。
        if (comp_active_) {
            hold_position_[i] = command.position;
        }
    }

    cache_status(
        time, true, true, false, static_cast<double>(base_age_ns) / 1e6, true, factory->arm_solve_->last_ik_iterations());
    if (comp_active_) {
        // 本拍全链路成功：提交冻结偏移（若刚经历过冻结）。
        commit_freeze(effective_offset_ns, time);
    }

    if (trajectory_finished(traj, traj_start_time_, traj_time)) {
        // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
        latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
        if (comp_active_) {
            // 轨迹走完但还没到「放下」的时刻：留在 HOLD 相继续把末端钉在 world，
            // 直到 exp_state 改变或新轨迹到达。夹爪闭合/抬升都在这个窗口里。
            hold_pose_ = traj.back().pos;
            traj.stop();
            state = TrajPhase::HOLD;
            RCLCPP_INFO(
                factory->node_->get_logger(), "cart_traj: 轨迹走完，进入 world 保持子相（锚点系终点 %.4f, %.4f, %.4f）",
                hold_pose_(0), hold_pose_(1), hold_pose_(2));
        } else {
            traj.stop();
            state = TrajPhase::STOP;
        }
    }

    return true;
}

bool CartTrajState::fetch_base_sample(const rclcpp::Time& time, BaseMotionSample* extrapolated, int64_t* age_ns) {
    if (extrapolated == nullptr || factory == nullptr || factory->base_motion_ == nullptr) {
        return false;
    }

    BaseMotionSample fresh;
    if (factory->base_motion_->copy_latest(&fresh)) {
        if (fresh.stamp_ns > last_base_.stamp_ns) {
            last_base_ = fresh;
        }
    } else if (!factory->base_motion_->ready()) {
        return false;
    }
    if (last_base_.stamp_ns <= 0) {
        return false;
    }

    const int64_t now_ns = time.nanoseconds();
    const int64_t age    = now_ns - last_base_.stamp_ns;
    if (age_ns != nullptr) {
        *age_ns = age;
    }
    if (age > comp_timeout_ns_ || age < -comp_timeout_ns_) {
        return false;
    }

    *extrapolated = arm_controller::extrapolate_base_motion(last_base_, now_ns, comp_extrapolation_ns_);
    return true;
}

bool CartTrajState::begin_motion(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr) {
        return false;
    }

    comp_vel_.setZero();
    comp_acc_.setZero();

    if (!comp_enabled_) {
        comp_active_      = false;
        freeze_offset_ns_ = 0;
        frozen_since_ns_  = 0;
        traj.start(time);
        traj_start_time_ = time;
        factory->arm_solve_->set_iteration_limit(0);
        // 位置约束类轨迹即使没有基座补偿也要热启动：用实测角作种子在奇异点
        // 附近会跳 IK 分支（joint3/joint4 超限、箱子被甩飞）。本段起点即实测角。
        if (pose_mode_ == PoseMode::kPositionOnly || pose_mode_ == PoseMode::kPositionAndToolAxis) {
            for (std::size_t i = 0; i < joint_count_; ++i) {
                ik_seed_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
            }
            ik_seed_valid_ = true;
        }
        return true;
    }

    BaseMotionSample sample;
    int64_t age_ns = 0;
    if (fetch_base_sample(time, &sample, &age_ns) && compensator_.set_anchor(sample)) {
        comp_active_      = true;
        freeze_offset_ns_ = 0;
        frozen_since_ns_  = 0;
        traj.start(time);
        traj_start_time_ = time;
        factory->arm_solve_->set_iteration_limit(ik_iterations_);
        // 逆解种子从实测角起步：热启动之后每拍沿用上一拍解（见 run 里的说明）。
        for (std::size_t i = 0; i < joint_count_; ++i) {
            ik_seed_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
        ik_seed_valid_                 = true;
        const Eigen::Matrix3d rotation = sample.orientation.toRotationMatrix();
        RCLCPP_INFO(
            factory->node_->get_logger(),
            "cart_traj: world 锚点已建立 (%.4f, %.4f, %.4f) m，yaw=%.2f deg；本段轨迹启用位姿补偿", sample.position.x(),
            sample.position.y(), sample.position.z(), std::atan2(rotation(1, 0), rotation(0, 0)) / kDegToRad);
        return true;
    }

    const int64_t waited_ns = start_wait_ns_ > 0 ? time.nanoseconds() - start_wait_ns_ : 0;
    if (start_wait_ns_ > 0 && waited_ns > comp_timeout_ns_) {
        // 底盘未就绪：降级为基座系语义。不拒绝运动、也不把整条序列卡死。
        comp_active_      = false;
        freeze_offset_ns_ = 0;
        frozen_since_ns_  = 0;
        traj.start(time);
        traj_start_time_ = time;
        factory->arm_solve_->set_iteration_limit(0);
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "cart_traj: 等待 %.0f ms 仍未收到基座状态（话题 '%s'），本段轨迹降级为基座系语义（无位姿补偿）",
            static_cast<double>(waited_ns) / 1e6,
            factory->base_motion_ != nullptr ? factory->base_motion_->topic().c_str() : "<unset>");
        return true;
    }

    // 还在等首帧：保持进入时的位姿，轨迹时钟不启动。
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    cache_status(time, false, false, true, 0.0, false, 0);
    return false;
}

void CartTrajState::mark_frozen(const rclcpp::Time& time) {
    const int64_t now_ns = time.nanoseconds();
    if (frozen_since_ns_ == 0) {
        frozen_since_ns_ = now_ns;
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "cart_traj: 基座状态不可用（首帧未到/断流/参考不可解），冻结轨迹并保持上一拍参考");
        return;
    }
    const int64_t frozen_ns = now_ns - frozen_since_ns_;
    if (frozen_ns > comp_freeze_warn_ns_) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal,
            "cart_traj: 已冻结 %.0f ms（告警阈值 %.0f ms，故障阈值 %.0f ms）；超过故障阈值将切回 idel",
            static_cast<double>(frozen_ns) / 1e6, static_cast<double>(comp_freeze_warn_ns_) / 1e6,
            static_cast<double>(comp_freeze_fault_ns_) / 1e6);
    }
}

void CartTrajState::commit_freeze(int64_t effective_offset_ns, const rclcpp::Time& time) {
    if (frozen_since_ns_ == 0) {
        return;
    }
    const int64_t frozen_ns = std::max<int64_t>(0, time.nanoseconds() - frozen_since_ns_);
    freeze_offset_ns_       = effective_offset_ns;
    frozen_since_ns_        = 0;
    RCLCPP_INFO(
        factory->node_->get_logger(), "cart_traj: 基座/参考恢复，冻结 %.1f ms，轨迹从停住处继续",
        static_cast<double>(frozen_ns) / 1e6);
}

bool CartTrajState::freeze_command(const rclcpp::Time& time) {
    if (factory == nullptr || factory->command_.size() != joint_count_) {
        return false;
    }
    // 冻结 = 保持上一拍下发的关节参考 + 前馈通道归零；不推进轨迹时钟。
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    for (auto& value : factory->base_ff_torque_) {
        value = 0.0f;
    }
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);

    mark_frozen(time);
    const int64_t frozen_ns = time.nanoseconds() - frozen_since_ns_;
    cache_status(time, true, false, true, 0.0, false, 0);
    return frozen_ns <= comp_freeze_fault_ns_;
}

bool CartTrajState::run_world_hold(const rclcpp::Time& time) {
    BaseMotionSample base;
    int64_t age_ns = 0;
    if (!fetch_base_sample(time, &base, &age_ns)) {
        if (!freeze_command(time)) {
            set_fault_stage("world hold: base motion state unavailable (frozen too long)");
            return false;
        }
        return true;
    }
    int64_t effective_offset_ns = freeze_offset_ns_;
    if (frozen_since_ns_ != 0) {
        effective_offset_ns += std::max<int64_t>(0, time.nanoseconds() - frozen_since_ns_);
    }

    comp_vel_.setZero();
    comp_acc_.setZero();
    if (!compensator_.compensate(hold_pose_, task_zero_, task_zero_, base, &comp_pose_, &comp_vel_, &comp_acc_)) {
        if (!freeze_command(time)) {
            set_fault_stage("world hold: compensation produced a non-finite reference");
            return false;
        }
        return true;
    }

    if (ik_seed_valid_ && ik_seed_.size() == static_cast<Eigen::Index>(joint_count_)) {
        joint_pos_ = ik_seed_;
    } else {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
    }

    try {
        if (!factory->arm_solve_->inverse_kinematic(comp_pose_, &joint_pos_) || !joint_pos_.allFinite()) {
            ++ik_failure_count_;
            RCLCPP_WARN_THROTTLE(
                factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal,
                "cart_traj/world-hold: 逆解失败（残余 %.4f m），冻结在上一拍参考（累计 %u 拍）",
                factory->arm_solve_->last_ik_error_norm(), ik_failure_count_);
            if (!freeze_command(time)) {
                set_fault_stage("world hold: inverse kinematics failed (frozen too long)");
                return false;
            }
            return true;
        }
        ik_seed_       = joint_pos_;
        ik_seed_valid_ = true;

        const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
        const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
        if (lower.size() == static_cast<Eigen::Index>(joint_count_)
            && upper.size() == static_cast<Eigen::Index>(joint_count_)) {
            for (std::size_t i = 0; i < joint_count_; ++i) {
                const auto index = static_cast<Eigen::Index>(i);
                if (joint_pos_(index) < lower(index) - kCartJointLimitSlack
                    || joint_pos_(index) > upper(index) + kCartJointLimitSlack) {
                    ++limit_reject_count_;
                    RCLCPP_WARN_THROTTLE(
                        factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal,
                        "cart_traj/world-hold: joint%zu 解出 %.4f rad，超出模型限位 [%.4f, %.4f]，冻结在上一拍参考"
                        "（累计 %u 拍）",
                        i + 1, joint_pos_(index), lower(index), upper(index), limit_reject_count_);
                    if (!freeze_command(time)) {
                        set_fault_stage("world hold: solution outside joint limits (frozen too long)");
                        return false;
                    }
                    return true;
                }
            }
        }

        if (!factory->arm_solve_->inverse_dynamic(joint_pos_, comp_vel_, comp_acc_, task_force_, &torque_)
            || torque_.size() != static_cast<Eigen::Index>(joint_count_) || !torque_.allFinite()) {
            if (!freeze_command(time)) {
                set_fault_stage("world hold: inverse dynamics failed (frozen too long)");
                return false;
            }
            return true;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal, "cart_traj/world-hold: solve failed: %s",
            error.what());
        if (!freeze_command(time)) {
            set_fault_stage("world hold: solve threw (frozen too long)");
            return false;
        }
        return true;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index    = static_cast<Eigen::Index>(i);
        auto& command       = factory->command_[i];
        command.position    = static_cast<float>(joint_pos_(index));
        command.velocity    = 0.0f;
        command.torque      = static_cast<float>(torque_(index));
        command.kp          = default_kp_[i];
        command.kd          = default_kd_[i];
        command.ki          = 0.0f;
        hold_position_[i]   = command.position;
    }

    cache_status(time, true, true, false, static_cast<double>(age_ns) / 1e6, true, factory->arm_solve_->last_ik_iterations());
    commit_freeze(effective_offset_ns, time);
    return true;
}

void CartTrajState::cache_status(const rclcpp::Time& time, bool base_state_valid, bool comp_active, bool frozen,
                                 double age_ms, bool ik_converged, int ik_iterations) {
    std::unique_lock<std::mutex> lock(status_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return;
    }

    status_snapshot_.comp_enabled         = comp_enabled_;
    status_snapshot_.comp_active          = comp_active;
    status_snapshot_.base_state_valid     = base_state_valid;
    status_snapshot_.world_hold_active    = (state == TrajPhase::HOLD);
    status_snapshot_.frozen               = frozen;
    const int64_t now_ns                  = time.nanoseconds();
    status_snapshot_.freeze_ms =
        frozen && frozen_since_ns_ != 0 ? static_cast<double>(now_ns - frozen_since_ns_) / 1e6 : 0.0;
    status_snapshot_.age_ms               = age_ms;
    status_snapshot_.ik_converged         = ik_converged;
    status_snapshot_.ik_iterations        = ik_iterations;
    status_snapshot_.ik_failure_count     = ik_failure_count_;
    status_snapshot_.limit_reject_count   = limit_reject_count_;
    status_snapshot_.channel              = static_cast<uint8_t>(factory->base_ff_channel_.load(std::memory_order_relaxed));
    status_snapshot_.linear_accel_norm    = comp_active ? last_base_.linear_acceleration.norm() : 0.0;
    status_snapshot_.angular_accel_norm   = comp_active ? last_base_.angular_acceleration.norm() : 0.0;
    status_snapshot_.anchor               = compensator_.anchor();
    status_snapshot_.stamp_ns             = now_ns;
    status_snapshot_.valid                = true;

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        if (i < static_cast<std::size_t>(status_snapshot_.feedforward.size())) {
            status_snapshot_.feedforward(index) =
                i < factory->base_ff_torque_.size() ? static_cast<double>(factory->base_ff_torque_[i]) : 0.0;
        }
        if (i < static_cast<std::size_t>(status_snapshot_.slow.size())) {
            status_snapshot_.slow(index) =
                i < factory->command_.size() ? static_cast<double>(factory->command_[i].torque) : 0.0;
        }
    }
}

void CartTrajState::publish_status() {
    if (status_pub_ == nullptr || factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    StatusSample snapshot;
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (!status_snapshot_.valid) {
            return;
        }
        snapshot = status_snapshot_;
    }

    status_msg_.header.stamp    = rclcpp::Time(snapshot.stamp_ns);
    status_msg_.header.frame_id = robot_msgs::contracts::kBaseFrame;
    status_msg_.comp_enabled    = snapshot.comp_enabled;
    status_msg_.comp_active     = snapshot.comp_active;
    status_msg_.base_state_valid = snapshot.base_state_valid;
    status_msg_.world_hold_active = snapshot.world_hold_active;
    status_msg_.world_hold_frozen = snapshot.frozen;
    status_msg_.freeze_ms        = snapshot.freeze_ms;
    status_msg_.base_state_age_ms = snapshot.age_ms;
    status_msg_.ik_converged     = snapshot.ik_converged;
    status_msg_.ik_iterations    = static_cast<uint32_t>(snapshot.ik_iterations > 0 ? snapshot.ik_iterations : 0);
    status_msg_.ik_failure_count = snapshot.ik_failure_count;
    status_msg_.limit_reject_count = snapshot.limit_reject_count;
    status_msg_.base_ff_channel  = snapshot.channel;

    const std::size_t count = joint_count_;
    status_msg_.feedforward_torque.resize(count);
    status_msg_.slow_torque.resize(count);
    status_msg_.saturation_count.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        status_msg_.feedforward_torque[i] =
            i < static_cast<std::size_t>(snapshot.feedforward.size()) ? snapshot.feedforward(index) : 0.0;
        status_msg_.slow_torque[i] = i < static_cast<std::size_t>(snapshot.slow.size()) ? snapshot.slow(index) : 0.0;
        status_msg_.saturation_count[i] = i < factory->base_ff_saturation_count_.size()
                                              ? factory->base_ff_saturation_count_[i].load(std::memory_order_relaxed)
                                              : 0;
    }
    status_msg_.base_linear_accel_norm  = snapshot.linear_accel_norm;
    status_msg_.base_angular_accel_norm = snapshot.angular_accel_norm;

    const Eigen::Vector3d translation            = snapshot.anchor.translation();
    const Eigen::Quaterniond orientation(snapshot.anchor.linear());
    status_msg_.anchor_pose.position.x           = translation.x();
    status_msg_.anchor_pose.position.y           = translation.y();
    status_msg_.anchor_pose.position.z           = translation.z();
    status_msg_.anchor_pose.orientation.w        = orientation.w();
    status_msg_.anchor_pose.orientation.x        = orientation.x();
    status_msg_.anchor_pose.orientation.y        = orientation.y();
    status_msg_.anchor_pose.orientation.z        = orientation.z();

    status_pub_->publish(status_msg_);
}
