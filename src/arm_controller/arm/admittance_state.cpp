#include "admittance_state.hpp"
#include "arm_fsm_state_preamble.hpp"

void AdmittanceState::load_admittance_parameters(const char* name, const Eigen::VectorXd& fallback, Eigen::VectorXd& destination) {
    if (factory == nullptr || factory->node_ == nullptr || name == nullptr || destination.size() != fallback.size()) {
        return;
    }

    std::vector<double> values;
    factory->node_->get_parameter(name, values);
    for (Eigen::Index i = 0; i < destination.size(); ++i) {
        destination(i) = i < static_cast<Eigen::Index>(values.size()) ? values[static_cast<std::size_t>(i)] : fallback(i);
    }
}

AdmittanceState::AdmittanceState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx))
    , traj(static_cast<int>(factory->task_dof_), static_cast<int>(kMaxArmTrajectoryPoints))
    , point(static_cast<int>(factory->task_dof_)) {
    joint_count_ = model_dof_from_context(ctx);
    task_dof_    = factory->task_dof_;
    joint_pos_.resize(static_cast<Eigen::Index>(joint_count_));
    joint_velocity_.resize(static_cast<Eigen::Index>(joint_count_));
    joint_acceleration_.setZero(static_cast<Eigen::Index>(joint_count_));
    model_torque_.resize(static_cast<Eigen::Index>(joint_count_));
    torque_residual_.resize(static_cast<Eigen::Index>(joint_count_));
    task_force_.setZero(static_cast<Eigen::Index>(task_dof_));
    task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_velocity_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_acceleration_.resize(static_cast<Eigen::Index>(task_dof_));
    position_error_.resize(static_cast<Eigen::Index>(task_dof_));
    velocity_error_.resize(static_cast<Eigen::Index>(task_dof_));
    torque_.resize(static_cast<Eigen::Index>(joint_count_));
    hold_position_.resize(joint_count_);
    gravity_.initialize(factory, joint_count_, name.c_str());
    admittance_mass_.resize(static_cast<Eigen::Index>(task_dof_));
    admittance_damping_.resize(static_cast<Eigen::Index>(task_dof_));
    admittance_stiffness_.resize(static_cast<Eigen::Index>(task_dof_));
    admittance_mass_.setOnes();
    admittance_damping_.setConstant(20.0);
    admittance_stiffness_.setZero();
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);

    Eigen::VectorXd default_mass      = Eigen::VectorXd::Ones(static_cast<Eigen::Index>(task_dof_));
    Eigen::VectorXd default_damping   = Eigen::VectorXd::Constant(static_cast<Eigen::Index>(task_dof_), 20.0);
    Eigen::VectorXd default_stiffness = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(task_dof_));
    load_admittance_parameters("admittance_mass", default_mass, admittance_mass_);
    load_admittance_parameters("admittance_damping", default_damping, admittance_damping_);
    load_admittance_parameters("admittance_stiffness", default_stiffness, admittance_stiffness_);

    admittance_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::AdmittanceCmd>(
        "arm_admittance", rclcpp::QoS(10), [this](const robot_msgs::msg::AdmittanceCmd& msg) {
            if (task_dof_ != 6) {
                RCLCPP_WARN(
                    factory->node_->get_logger(),
                    "admittance: 当前任务维度 %zu，导纳轨迹contract仍为 6 维，拒绝装载", task_dof_);
                return;
            }
            if (trajectory_active_ || !load_trajectory_from_message(msg.position, msg.seconds, task_dof_, &traj)) {
                return;
            }
            const auto now = factory->node_->get_clock()->now();
            traj.start(now);
            traj_start_time_           = now;
            last_update_time_          = now;
            desired_task_position_     = traj.front().pos;
            desired_task_velocity_     = traj.front().vel;
            desired_task_acceleration_ = traj.front().acc;
            trajectory_active_         = true;
        });
}

bool AdmittanceState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;

    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i))      = factory->state_[i].position;
        joint_velocity_(static_cast<Eigen::Index>(i)) = factory->state_[i].velocity;
    }
    try {
        if (!factory->arm_solve_->forward_kinematic(joint_pos_, &task_position_)
            || task_position_.size() != static_cast<Eigen::Index>(task_dof_) || !task_position_.allFinite()) {
            return false;
        }
    } catch (const std::exception&) {
        return false;
    }

    traj.stop();
    trajectory_active_     = false;
    desired_task_position_ = task_position_;
    desired_task_velocity_.setZero();
    desired_task_acceleration_.setZero();
    task_force_.setZero();
    last_update_time_ = time;
    // 轨迹未激活时按锁存值保持；进入时锁存一次当前位置（理由同 CartTrajState::enter）。
    latch_joint_position(factory, joint_count_, &hold_position_);
    return true;
}

bool AdmittanceState::exit(const std::string& next_state) {
    (void)next_state;
    // 必须清理：check_switch() 的切换前提是 !trajectory_active_，若离开时不清零，
    // 再次进入本状态或经由失败路径切换时会被永久挡住。
    traj.stop();
    trajectory_active_ = false;
    return true;
}

const std::string& AdmittanceState::check_switch() const {
    if (factory != nullptr && !trajectory_active_ && !factory->exp_state_name.empty() && factory->exp_state_name != fsm_name_) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool AdmittanceState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->model_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    if (!trajectory_active_) {
        write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
        return true;
    }

    traj.update(time, point);
    if (point.pos.size() != static_cast<Eigen::Index>(task_dof_) || point.vel.size() != static_cast<Eigen::Index>(task_dof_)
        || point.acc.size() != static_cast<Eigen::Index>(task_dof_) || !point.pos.allFinite() || !point.vel.allFinite()
        || !point.acc.allFinite()) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance trajectory sampling");
        return false;
    }

    double dt         = (time - last_update_time_).seconds();
    last_update_time_ = time;
    if (!std::isfinite(dt) || dt < 0.0) {
        dt = 0.0;
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index       = static_cast<Eigen::Index>(i);
        joint_pos_(index)      = factory->state_[i].position;
        joint_velocity_(index) = factory->state_[i].velocity;
    }
    joint_acceleration_.setZero();

    try {
        if (!factory->model_->inverse_dynamic(joint_pos_, joint_velocity_, joint_acceleration_, &model_torque_)
            || !accumulate_payload_torque(factory, joint_pos_, joint_velocity_, joint_acceleration_, &model_torque_)) {
            traj.stop();
            trajectory_active_ = false;
            set_fault_stage("Admittance inverse dynamics");
            return false;
        }
    } catch (const std::exception&) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance inverse dynamics");
        return false;
    }
    // 外力残差 = 实测力矩 − 模型力矩 − 基座加速度前馈。
    // 第三项是**已知输入**：它由控制器出口叠进 effort，实测力矩里一定含它；不扣掉的话
    // 基座一加速就会被导纳当成外界推力（0.75 m/s² 时约 0.6 N·m/关节，等效 2 N 以上），
    // 手臂会朝基座加速度的反方向「退让」。
    const bool base_ff_applied =
        factory->base_ff_channel_.load(std::memory_order_relaxed)
        == static_cast<int>(FSMArmControlFactory::BaseFfChannel::kMotion);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index          = static_cast<Eigen::Index>(i);
        const double base_ff_term = (base_ff_applied && i < factory->base_ff_torque_.size())
                                        ? static_cast<double>(factory->base_ff_torque_[i])
                                        : 0.0;
        torque_residual_(index) = factory->state_[i].torque - model_torque_(index) - base_ff_term;
    }
    try {
        if (!factory->arm_solve_->static_force(joint_pos_, torque_residual_, &task_force_)) {
            traj.stop();
            trajectory_active_ = false;
            set_fault_stage("Admittance static force mapping");
            return false;
        }
    } catch (const std::exception&) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance static force mapping");
        return false;
    }

    position_error_.noalias() = desired_task_position_ - point.pos;
    velocity_error_.noalias() = desired_task_velocity_ - point.vel;
    desired_task_acceleration_ =
        point.acc
        + (task_force_ - admittance_damping_.cwiseProduct(velocity_error_) - admittance_stiffness_.cwiseProduct(position_error_))
              .cwiseQuotient(admittance_mass_);
    desired_task_velocity_.noalias() += desired_task_acceleration_ * dt;
    desired_task_position_.noalias() += desired_task_velocity_ * dt;
    if (!desired_task_position_.allFinite() || !desired_task_velocity_.allFinite() || !desired_task_acceleration_.allFinite()) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance command integration");
        return false;
    }

    try {
        task_force_.setZero();
        if (!factory->arm_solve_->inverse_kinematic(desired_task_position_, &joint_pos_)
            || !factory->arm_solve_->inverse_velocity(joint_pos_, desired_task_velocity_, &torque_)
            || !factory->arm_solve_->inverse_dynamic(
                joint_pos_, desired_task_velocity_, desired_task_acceleration_, task_force_, &model_torque_)) {
            traj.stop();
            trajectory_active_ = false;
            set_fault_stage("Admittance solve");
            return false;
        }
    } catch (const std::exception&) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance solve");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(joint_pos_(index));
        command.velocity = static_cast<float>(torque_(index));
        command.torque   = static_cast<float>(model_torque_(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    if (trajectory_finished(traj, traj_start_time_, time)) {
        traj.stop();
        trajectory_active_ = false;
    }
    return true;
}
