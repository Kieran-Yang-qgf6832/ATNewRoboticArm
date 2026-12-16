#include "joint_traj_state.hpp"
#include "arm_fsm_state_preamble.hpp"

JointTrajState::JointTrajState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , point(model_dof_from_context(ctx))
    , traj(model_dof_from_context(ctx), static_cast<int>(kMaxArmTrajectoryPoints))
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    joint_count_ = model_dof_from_context(ctx);
    torque.resize(static_cast<Eigen::Index>(joint_count_));
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);
    hold_position_.resize(joint_count_);
    gravity_.initialize(factory, joint_count_, name.c_str());

    // 多路点 C3 轨迹：configure 与限位解析只在构造阶段做一次；订阅回调负责规划，
    // run() 只采样，不再分配内存。首节点（当前实测关节角）之外最多 kMaxArmTrajectoryPoints 个。
    waypoint_traj_.configure(static_cast<int>(joint_count_), static_cast<int>(kMaxArmTrajectoryPoints) + 1);
    const Eigen::VectorXd* urdf_velocity = factory->model_ != nullptr ? &factory->model_->upper_joint_vel() : nullptr;
    waypoint_max_vel_                   = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_vel", 1.0, urdf_velocity);
    waypoint_max_acc_                   = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_acc", 2.0, nullptr);
    waypoint_max_jerk_                  = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_jerk", 10.0, nullptr);
    waypoint_pos_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_vel_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_acc_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_jerk_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_duration_pub_ = factory->node_->create_publisher<std_msgs::msg::Float64>("arm_waypoints_duration", rclcpp::QoS(10));

    joint_trajectory_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::JointTrajCmd>(
        robot_msgs::contracts::kArmJointTrajTopic, rclcpp::QoS(10), [this](const robot_msgs::msg::JointTrajCmd& msg) {
            if (state != TrajPhase::STOP || !load_trajectory_from_message(msg.position, msg.seconds, joint_count_, &traj)) {
                return;
            }
            // O19：首点重定基到上一帧命令。发布者的 wp0 是发送时刻的实测，与控制器
            // 手里的命令差一个等待期间的塌陷/下垂，直接用它起步就是段首台阶。
            rebase_first_point_on_last_command(factory, joint_count_, &traj, "joint_traj");
            const auto now = factory->node_->get_clock()->now();
            traj.start(now);
            traj_start_time_ = now;
            state            = TrajPhase::MOVING;
        });

    waypoint_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::WaypointTrajCmd>(
        "arm_joint_waypoints", rclcpp::QoS(10),
        [this](const robot_msgs::msg::WaypointTrajCmd& msg) { on_waypoint_command(msg); });
}

void JointTrajState::on_waypoint_command(const robot_msgs::msg::WaypointTrajCmd& msg) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || state != TrajPhase::STOP) {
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

    if (msg.space != robot_msgs::msg::WaypointTrajCmd::SPACE_JOINT) {
        RCLCPP_ERROR(logger, "arm_joint_waypoints expects space=SPACE_JOINT(0), got %u; ignored", static_cast<unsigned>(msg.space));
        return;
    }

    const std::size_t user_count = msg.waypoints.size();
    if (user_count < 1 || user_count > static_cast<std::size_t>(kMaxArmTrajectoryPoints)) {
        RCLCPP_ERROR(logger, "Joint waypoint trajectory expects 1..%d waypoints, got %zu; ignored", kMaxArmTrajectoryPoints, user_count);
        return;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        const auto& waypoint = msg.waypoints[i];
        if (waypoint.pos.size() != joint_count_) {
            RCLCPP_ERROR(
                logger, "Joint waypoint %zu has %zu values, expected %zu; ignored", i + 1, waypoint.pos.size(), joint_count_);
            return;
        }
        for (const float value : waypoint.pos) {
            if (!std::isfinite(value)) {
                RCLCPP_ERROR(logger, "Joint waypoint %zu contains a non-finite value; ignored", i + 1);
                return;
            }
        }
    }

    // 首节点补「上一帧命令」而不是实测（O19）：实测与命令相差一个等待期间的塌陷，
    // 用它起步会在 t=0 打出一个位置台阶。首点的合法性检查仍然针对实测做。
    const auto dof = static_cast<Eigen::Index>(joint_count_);
    // 起点必须是合法状态：仿真若在控制器激活前跌落/撞限位，实测关节可能已经越界。
    const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
    const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
    if (lower.size() == dof && upper.size() == dof) {
        for (Eigen::Index i = 0; i < dof; ++i) {
            const double measured = factory->state_[static_cast<std::size_t>(i)].position;
            if (measured < lower(i) - 1e-6 || measured > upper(i) + 1e-6) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger,
                    "Joint waypoint trajectory REJECTED: measured joint%ld = %.6f rad is outside the model limit "
                    "[%.6f, %.6f]; reset the arm before planning",
                    static_cast<long>(i + 1), measured, lower(i), upper(i));
                publish_duration(0.0);
                return;
            }
        }
    }
    std::vector<Eigen::VectorXd> nodes(user_count + 1, Eigen::VectorXd::Zero(dof));
    const bool have_last_command = factory->command_.size() == joint_count_;
    for (Eigen::Index i = 0; i < dof; ++i) {
        const auto index = static_cast<std::size_t>(i);
        nodes[0](i)      = have_last_command ? factory->command_[index].position : factory->state_[index].position;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        const auto& values = msg.waypoints[i].pos;
        for (Eigen::Index j = 0; j < dof; ++j) {
            nodes[i + 1](j) = values[static_cast<std::size_t>(j)];
        }
    }

    const WaypointTrajectory::Limits limits{waypoint_max_vel_, waypoint_max_acc_, waypoint_max_jerk_};
    std::string error;
    if (!waypoint_traj_.plan(
            nodes, limits, msg.total_duration, factory->model_->lower_joint_limit(), factory->model_->upper_joint_limit(), &error)) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(logger, "Joint waypoint trajectory planning failed: %s", error.c_str());
        publish_duration(0.0);
        return;
    }

    publish_duration(waypoint_traj_.duration());
    traj_start_time_ = factory->node_->get_clock()->now();
    waypoint_active_ = true;
    state            = TrajPhase::MOVING;
}

bool JointTrajState::run_waypoint_motion(const rclcpp::Time& time) {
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
        if (!factory->model_->inverse_dynamic(waypoint_pos_, waypoint_vel_, waypoint_acc_, &torque) || torque.size() != dof
            || !accumulate_payload_torque(factory, waypoint_pos_, waypoint_vel_, waypoint_acc_, &torque)
            || !torque.allFinite()) {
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
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(waypoint_pos_(index));
        command.velocity = static_cast<float>(waypoint_vel_(index));
        command.torque   = static_cast<float>(torque(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    if (elapsed >= waypoint_traj_.duration()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
        latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
    }
    return true;
}

bool JointTrajState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || default_kp_.size() != joint_count_ || default_kd_.size() != joint_count_) {
        return false;
    }

    state = TrajPhase::STOP;
    traj.stop();
    // 多路点轨迹不跨状态保留：清标志后 waypoint_traj_ 不会被采样。
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    // 进入时锁存一次当前位置（理由同 CartTrajState::enter）。
    latch_joint_position(factory, joint_count_, &hold_position_);
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    return true;
}

bool JointTrajState::exit(const std::string& next_state) {
    (void)next_state;
    traj.stop();
    state                 = TrajPhase::STOP;
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    return true;
}

const std::string& JointTrajState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty() || factory->exp_state_name == fsm_name_) {
        return fsm_name_;
    }
    // 运动中允许被 idel 打断：exit() 会停掉轨迹，IDELState::enter() 再锁存当前位姿并
    // 保持——这就是「停止」的语义（tasks 的 joint_console stop 依赖它）。
    // 其余目标仍要求轨迹走完（STOP）才切换，避免中途直接跳进另一条轨迹。
    if (state == TrajPhase::STOP || factory->exp_state_name == kIdelStateName) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool JointTrajState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->state_.size() != joint_count_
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
    } else if (waypoint_active_) {
        return run_waypoint_motion(time);
    } else if (state == TrajPhase::MOVING) {
        traj.update(time, point);
        if (point.pos.size() != static_cast<Eigen::Index>(joint_count_) || point.vel.size() != static_cast<Eigen::Index>(joint_count_)
            || point.acc.size() != static_cast<Eigen::Index>(joint_count_) || !point.pos.allFinite() || !point.vel.allFinite()
            || !point.acc.allFinite()) {
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Joint trajectory sampling");
            return false;
        }

        try {
            if (!factory->model_->inverse_dynamic(point.pos, point.vel, point.acc, &torque)
                || torque.size() != static_cast<Eigen::Index>(joint_count_)
                || !accumulate_payload_torque(factory, point.pos, point.vel, point.acc, &torque)
                || !torque.allFinite()) {
                state = TrajPhase::STOP;
                traj.stop();
                set_fault_stage("Joint trajectory inverse dynamics");
                return false;
            }
        } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(
                factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleNormal, "Joint trajectory inverse dynamics failed: %s",
                error.what());
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Joint trajectory inverse dynamics");
            return false;
        }

        for (std::size_t i = 0; i < joint_count_; ++i) {
            const auto index = static_cast<Eigen::Index>(i);
            auto& command    = factory->command_[i];
            command.position = static_cast<float>(point.pos(index));
            command.velocity = static_cast<float>(point.vel(index));
            command.torque   = static_cast<float>(torque(index));
            command.kp       = default_kp_[i];
            command.kd       = default_kd_[i];
            command.ki       = 0.0f;
        }

        if (trajectory_finished(traj, traj_start_time_, time)) {
            traj.stop();
            state = TrajPhase::STOP;
            // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
            latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
        }
    }
    return true;
}
