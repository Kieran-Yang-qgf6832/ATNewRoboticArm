#include "paramter_measure_state.hpp"
#include "arm_fsm_state_preamble.hpp"

ParamterMeasureState::ParamterMeasureState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx))
    , move_to_start_trajectory_(factory->model_->dof(), 4) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    std::vector<std::string> joints;
    factory->node_->get_parameter("joints", joints);
    joint_count_ = joints.size();
    factory->node_->get_parameter("default_kp", default_kp_param_);
    factory->node_->get_parameter("default_kd", default_kd_param_);
    factory->node_->get_parameter("measure_trajectory_period", trajectory_period_);
    factory->node_->get_parameter("measure_trajectory_repeat_cnt", trajectory_repeat_cnt_);
    factory->node_->get_parameter("measure_move_to_start_duration", move_to_start_duration_);
    factory->node_->get_parameter("measure_csv_file_path", measure_csv_file_path_);
    factory->node_->get_parameter("measure_record_sample_rate", measure_record_sample_rate_);
    // O10：激励轨迹的随机种子。0 = 每次按当前时间随机（不可复现），非 0 = 固定可复现。
    int64_t measure_trajectory_seed = 0;
    factory->node_->get_parameter("measure_trajectory_seed", measure_trajectory_seed);
    double end_effector_x_lower_limit;
    double end_effector_x_upper_limit;
    double end_effector_y_lower_limit;
    double end_effector_y_upper_limit;
    double end_effector_z_lower_limit;
    double end_effector_z_upper_limit;
    double traj_torque_limit_rate;
    double end_effector_tool_offset;
    double traj_collision_safe_distance;
    double traj_ground_clearance;
    factory->node_->get_parameter("measure_traj_torque_limit_rate", traj_torque_limit_rate);
    factory->node_->get_parameter("measure_end_effector_tool_offset", end_effector_tool_offset);
    // O12：碰撞限制。0 = 关闭。实际生效值会打进 "激励约束：" 日志行。
    factory->node_->get_parameter("measure_traj_collision_safe_distance", traj_collision_safe_distance);
    factory->node_->get_parameter("measure_traj_ground_clearance", traj_ground_clearance);
    factory->node_->get_parameter("measure_end_effector_x_lower_limit", end_effector_x_lower_limit);
    factory->node_->get_parameter("measure_end_effector_x_upper_limit", end_effector_x_upper_limit);
    factory->node_->get_parameter("measure_end_effector_y_lower_limit", end_effector_y_lower_limit);
    factory->node_->get_parameter("measure_end_effector_y_upper_limit", end_effector_y_upper_limit);
    factory->node_->get_parameter("measure_end_effector_z_lower_limit", end_effector_z_lower_limit);
    factory->node_->get_parameter("measure_end_effector_z_upper_limit", end_effector_z_upper_limit);

    const std::size_t param_capacity = std::max({joint_count_, default_kp_param_.size(), default_kd_param_.size()});
    default_kp_param_.reserve(param_capacity);
    default_kd_param_.reserve(param_capacity);
    hold_position_.resize(joint_count_);
    default_kp_.resize(joint_count_);
    default_kd_.resize(joint_count_);
    target_position_.resize(joint_count_);
    excitation_start_position_.resize(joint_count_);
    excitation_end_position_.resize(joint_count_);
    measured_position_.resize(joint_count_);
    measured_velocity_.resize(joint_count_);
    measured_acceleration_.resize(joint_count_);
    measured_torque_.resize(joint_count_);
    prev_position_.resize(joint_count_);
    prev_velocity_.resize(joint_count_);
    start_point_.pos.resize(joint_count_);
    start_point_.vel.resize(joint_count_);
    start_point_.acc.resize(joint_count_);
    end_point_.pos.resize(joint_count_);
    end_point_.vel.resize(joint_count_);
    end_point_.acc.resize(joint_count_);

    trajectory_period_          = trajectory_period_ > 0.0 ? trajectory_period_ : 10.0;
    trajectory_repeat_cnt_      = trajectory_repeat_cnt_ > 0 ? trajectory_repeat_cnt_ : 1;
    move_to_start_duration_     = move_to_start_duration_ > 0.0 ? move_to_start_duration_ : 3.0;
    measure_record_sample_rate_ = measure_record_sample_rate_ > 0.0 ? measure_record_sample_rate_ : 500.0;
    if (measure_csv_file_path_.empty()) {
        measure_csv_file_path_ = "measured_for_identification.csv";
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        default_kp_[i] = i < default_kp_param_.size() ? static_cast<float>(default_kp_param_[i]) : 0.0f;
        default_kd_[i] = i < default_kd_param_.size() ? static_cast<float>(default_kd_param_[i]) : 0.0f;
    }

    const std::string urdf_path = factory->node_->get_parameter("urdf_path").as_string();
    const std::string end_effector_frame =
        factory->node_->has_parameter("end_effector_frame") ? factory->node_->get_parameter("end_effector_frame").as_string()
                                                            : "link6";
    excitation_trajectory_ = std::make_shared<ExcitationTrajectory>(urdf_path, end_effector_frame);
    excitation_trajectory_->set_seed(static_cast<std::uint64_t>(measure_trajectory_seed));
    excitation_trajectory_->end_effector_x_lower_limit   = end_effector_x_lower_limit;
    excitation_trajectory_->end_effector_x_upper_limit   = end_effector_x_upper_limit;
    excitation_trajectory_->end_effector_y_lower_limit   = end_effector_y_lower_limit;
    excitation_trajectory_->end_effector_y_upper_limit   = end_effector_y_upper_limit;
    excitation_trajectory_->end_effector_z_lower_limit   = end_effector_z_lower_limit;
    excitation_trajectory_->end_effector_z_upper_limit   = end_effector_z_upper_limit;
    excitation_trajectory_->traj_torque_limit_rate       = traj_torque_limit_rate;
    excitation_trajectory_->end_effector_tool_offset     = end_effector_tool_offset;
    excitation_trajectory_->traj_collision_safe_distance = traj_collision_safe_distance;
    excitation_trajectory_->traj_ground_clearance        = traj_ground_clearance;
    paramter_identify_                                   = std::make_unique<ParamterIdentify>(urdf_path);
    const auto record_capacity =
        static_cast<int>(std::ceil(trajectory_period_ * static_cast<double>(trajectory_repeat_cnt_) * measure_record_sample_rate_)) + 2;
    paramter_identify_->application_memory(record_capacity, static_cast<int>(joint_count_));
}

bool ParamterMeasureState::enter(const std::string& last_state, const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || last_state != "idel" || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || excitation_trajectory_ == nullptr || paramter_identify_ == nullptr) {
        return false;
    }

    if (!paramter_identify_->reset_recording()) {
        RCLCPP_WARN(factory->node_->get_logger(), "Previous parameter identification CSV save is still running");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        hold_position_[i] = factory->state_[i].position;
        auto& command     = factory->command_[i];
        command.position  = hold_position_[i];
        command.velocity  = 0.0f;
        command.torque    = 0.0f;
        command.kp        = default_kp_[i];
        command.kd        = default_kd_[i];
        command.ki        = 0.0f;
    }

    measure_done_                 = false;
    trajectory_generation_failed_ = false;
    csv_save_requested_           = false;
    record_full_warned_           = false;
    has_prev_sample_              = false;
    measure_phase_                = MeasurePhase::WaitingForTrajectory;
    phase_start_time_             = time;
    measure_start_time_           = time;
    excitation_trajectory_->generate(trajectory_period_, trajectory_repeat_cnt_);

    return true;
}

bool ParamterMeasureState::exit(const std::string& next_state) {
    return next_state == "idel";
}

const std::string& ParamterMeasureState::check_switch() const {
    if (factory != nullptr && measure_phase_ == MeasurePhase::HoldingEnd && factory->exp_state_name == kIdelStateName) {
        return kIdelStateName;
    }
    return fsm_name_;
}

bool ParamterMeasureState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || excitation_trajectory_ == nullptr || paramter_identify_ == nullptr
        || factory->state_.size() != joint_count_ || factory->command_.size() != joint_count_) {
        return false;
    }

    if (measure_phase_ == MeasurePhase::WaitingForTrajectory) {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            auto& command    = factory->command_[i];
            command.position = hold_position_[i];
            command.velocity = 0.0f;
            command.torque   = 0.0f;
            command.kp       = default_kp_[i];
            command.kd       = default_kd_[i];
            command.ki       = 0.0f;
        }

        if (trajectory_generation_failed_ || excitation_trajectory_->generate_failed()) {
            return false;
        }
        if (!excitation_trajectory_->generate_is_finished()) {
            return true;
        }

        const auto zero_duration    = rclcpp::Duration::from_seconds(0.0);
        const double total_duration = trajectory_period_ * static_cast<double>(trajectory_repeat_cnt_);
        if (!excitation_trajectory_->get_target_position(zero_duration, excitation_start_position_)
            || !excitation_trajectory_->get_target_position(rclcpp::Duration::from_seconds(total_duration), excitation_end_position_)
            || excitation_start_position_.size() != static_cast<Eigen::Index>(joint_count_)
            || excitation_end_position_.size() != static_cast<Eigen::Index>(joint_count_) || !excitation_start_position_.allFinite()
            || !excitation_end_position_.allFinite()) {
            return false;
        }

        start_point_.time = zero_duration;
        end_point_.time   = zero_duration;

        for (std::size_t i = 0; i < joint_count_; ++i) {
            start_point_.pos(static_cast<Eigen::Index>(i)) = hold_position_[i];
        }
        start_point_.vel.setZero();
        start_point_.acc.setZero();

        end_point_.pos = excitation_start_position_;
        end_point_.vel.setZero();
        end_point_.acc.setZero();

        move_to_start_trajectory_.add_point(start_point_, zero_duration);
        move_to_start_trajectory_.add_point(end_point_, rclcpp::Duration::from_seconds(move_to_start_duration_));
        move_to_start_trajectory_.start(time);
        phase_start_time_ = time;
        // O10：把实际生效的种子与可行性诊断一并打出来——种子用于复现，
        // violation 必须为 0（不为 0 时 generate_failed() 已置位，run() 会直接失败）。
        RCLCPP_INFO(
            factory->node_->get_logger(),
            "激励轨迹就绪：可辨识参数 %d 个，seed=%lu，原始违例 %.3e rad，缩放 %.4f，最终违例 %.3e rad，得分 %.4f",
            excitation_trajectory_->get_available_param_num(), static_cast<unsigned long>(excitation_trajectory_->get_seed()),
            excitation_trajectory_->get_raw_violation(), excitation_trajectory_->get_applied_scale(),
            excitation_trajectory_->get_final_violation(), excitation_trajectory_->get_final_score());
        // 约束的实际生效值也必须打出来（C6：写错的参数名不会有任何提示）。
        // O12：碰撞约束的实际生效值与违例量也在这里打出来——判断「碰撞约束到底有没有在
        // 约束优化」只能看这一行，不能只看 YAML（C6 的教训）。
        RCLCPP_INFO(
            factory->node_->get_logger(),
            "激励约束：关节软限位 %.3f，力矩上限 %.3f×额定，末端工具偏移 %.4f m，末端 z 下限 %.4f m，"
            "连杆间安全间距 %.4f m，地面净空 %.4f m，碰撞违例 %.3e",
            excitation_trajectory_->traj_pos_soft_limit_rate, excitation_trajectory_->traj_torque_limit_rate,
            excitation_trajectory_->end_effector_tool_offset, excitation_trajectory_->end_effector_z_lower_limit,
            excitation_trajectory_->traj_collision_safe_distance, excitation_trajectory_->traj_ground_clearance,
            excitation_trajectory_->get_collision_violation());
        measure_phase_ = MeasurePhase::MovingToStart;
    }

    if (measure_phase_ == MeasurePhase::MovingToStart) {
        move_to_start_trajectory_.update(time, move_to_start_point_);
        if (move_to_start_point_.pos.size() != static_cast<Eigen::Index>(joint_count_) || !move_to_start_point_.pos.allFinite()) {
            return false;
        }

        const bool has_velocity =
            move_to_start_point_.vel.size() == static_cast<Eigen::Index>(joint_count_) && move_to_start_point_.vel.allFinite();
        for (std::size_t i = 0; i < joint_count_; ++i) {
            auto& command    = factory->command_[i];
            command.position = static_cast<float>(move_to_start_point_.pos(static_cast<Eigen::Index>(i)));
            command.velocity = has_velocity ? static_cast<float>(move_to_start_point_.vel(static_cast<Eigen::Index>(i))) : 0.0f;
            command.torque   = 0.0f;
            command.kp       = default_kp_[i];
            command.kd       = default_kd_[i];
            command.ki       = 0.0f;
        }

        if ((time - phase_start_time_).seconds() < move_to_start_duration_) {
            return true;
        }

        measure_start_time_ = time;
        measure_phase_      = MeasurePhase::ExecutingTrajectory;
        return true;
    }

    if (measure_phase_ == MeasurePhase::ExecutingTrajectory) {
        const rclcpp::Duration elapsed = time - measure_start_time_;
        const double total_duration    = trajectory_period_ * static_cast<double>(trajectory_repeat_cnt_);
        const bool trajectory_finished = elapsed.seconds() >= total_duration;
        if (trajectory_finished) {
            target_position_ = excitation_end_position_;
        } else if (
            !excitation_trajectory_->get_target_position(elapsed, target_position_)
            || target_position_.size() != static_cast<Eigen::Index>(joint_count_) || !target_position_.allFinite()) {
            return false;
        }

        const bool has_acceleration = factory->state_acceleration_.size() == joint_count_;
        for (std::size_t i = 0; i < joint_count_; ++i) {
            const auto index          = static_cast<Eigen::Index>(i);
            measured_position_(index) = factory->state_[i].position;
            measured_velocity_(index) = factory->state_[i].velocity;
            measured_torque_(index)   = factory->state_[i].torque;
            // 真实加速度（O8）：MuJoCo 的 qacc。取不到就记 0，报告里会体现出来。
            measured_acceleration_(index) = has_acceleration ? factory->state_acceleration_[i] : 0.0;
        }
        // 带载辨识：先把已知的负载力矩从实测力矩中扣除，否则块的质量会被算进连杆参数。
        if (!accumulate_payload_torque(
                factory, measured_position_, measured_velocity_, measured_acceleration_, &measured_torque_, -1.0)) {
            return false;
        }
        // O8 的最后一环：**时间对齐**。
        //
        // MuJoCo 的 mj_step 是「先 mj_forward 算出 qacc，再积分」：步进结束后
        // mj_data 里的 qacc 是在**步进之前**的状态上算出来的
        //     qacc_k = f(q_{k-1}, v_{k-1}, tau_k)
        // 而 qpos/qvel 已经是步进**之后**的 S_k。两者差一拍，直接配对会让刚体方程
        // M(q)q̈ + h(q,q̇) = τ 对不上——实测模型残差 0.25%（平缓轨迹）。
        // 把位置/速度**延后一拍**再与加速度/力矩配对后，残差降到 **0.0003%**（机器精度）。
        // 时间列同样用上一拍的时间，保持三元组自洽。
        if (has_prev_sample_) {
            const std::size_t remaining =
                paramter_identify_->record_value(prev_position_, prev_velocity_, measured_acceleration_, measured_torque_, prev_time_);
            if (remaining == 0 && !record_full_warned_) {
                // 缓冲区写满：后续样本会被静默丢弃，这里只告警一次，避免实时线程刷屏。
                record_full_warned_ = true;
                RCLCPP_WARN(
                    factory->node_->get_logger(), "measure 记录缓冲区已满（%zu 个样本），后续样本被丢弃；请调大 measure_record_sample_rate",
                    paramter_identify_->record_capacity());
            }
        }
        prev_position_   = measured_position_;
        prev_velocity_   = measured_velocity_;
        prev_time_       = time.seconds();
        has_prev_sample_ = true;

        if (trajectory_finished) {
            measure_done_  = true;
            measure_phase_ = MeasurePhase::HoldingEnd;
            if (!csv_save_requested_) {
                csv_save_requested_ = paramter_identify_->save_csv(measure_csv_file_path_);
            }
        }
    } else if (measure_phase_ == MeasurePhase::HoldingEnd) {
        target_position_ = excitation_end_position_;
    }

    if (target_position_.size() != static_cast<Eigen::Index>(joint_count_) || !target_position_.allFinite()) {
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(target_position_(static_cast<Eigen::Index>(i)));
        command.velocity = 0.0f;
        command.torque   = 0.0f;
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    return true;
}
