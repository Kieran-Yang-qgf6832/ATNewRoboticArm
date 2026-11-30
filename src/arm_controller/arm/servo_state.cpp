#include "servo_state.hpp"
#include "arm_fsm_state_preamble.hpp"

ServoState::ServoState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    joint_count_ = model_dof_from_context(ctx);
    task_dof_    = factory->task_dof_;
    joint_pos_.resize(static_cast<Eigen::Index>(joint_count_));
    joint_velocity_.resize(static_cast<Eigen::Index>(joint_count_));
    task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_velocity_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_acceleration_.resize(static_cast<Eigen::Index>(task_dof_));
    task_force_.setZero(static_cast<Eigen::Index>(task_dof_));
    torque_.resize(static_cast<Eigen::Index>(joint_count_));
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);

    servo_ctrl_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::ServoCtrlCmd>(
        robot_msgs::contracts::kArmServoTopic, rclcpp::QoS(10), [this](const robot_msgs::msg::ServoCtrlCmd& msg) {
            // Vector.pos 承载该命令分量的数值，vel/acc 为轨迹点导数，伺服为单条控制指令只读取 pos。
            if (msg.velocity.pos.size() != task_dof_) {
                return;
            }
            for (std::size_t i = 0; i < task_dof_; ++i) {
                desired_task_velocity_(static_cast<Eigen::Index>(i)) = msg.velocity.pos[i];
            }
            desired_task_acceleration_.setZero();
            if (msg.acceleration.pos.size() == task_dof_) {
                for (std::size_t i = 0; i < task_dof_; ++i) {
                    desired_task_acceleration_(static_cast<Eigen::Index>(i)) = msg.acceleration.pos[i];
                }
            }
            task_force_.setZero();
            if (msg.force.pos.size() == task_dof_) {
                for (std::size_t i = 0; i < task_dof_; ++i) {
                    task_force_(static_cast<Eigen::Index>(i)) = msg.force.pos[i];
                }
            }
        });
}

bool ServoState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;

    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }
    try {
        if (!factory->arm_solve_->forward_kinematic(joint_pos_, &task_position_)
            || task_position_.size() != static_cast<Eigen::Index>(task_dof_) || !task_position_.allFinite()) {
            return false;
        }
    } catch (const std::exception&) {
        return false;
    }

    desired_task_position_ = task_position_;
    desired_task_velocity_.setZero();
    desired_task_acceleration_.setZero();
    task_force_.setZero();
    last_update_time_ = time;
    return true;
}

bool ServoState::exit(const std::string& next_state) {
    (void)next_state;
    return true;
}

const std::string& ServoState::check_switch() const {
    if (factory != nullptr && !factory->exp_state_name.empty() && factory->exp_state_name != fsm_name_) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool ServoState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    double dt         = (time - last_update_time_).seconds();
    last_update_time_ = time;
    if (!std::isfinite(dt) || dt < 0.0) {
        dt = 0.0;
    }

    desired_task_position_.noalias() += desired_task_velocity_ * dt;
    if (!desired_task_position_.allFinite()) {
        set_fault_stage("Servo target integration");
        return false;
    }

    // 用当前实测关节角作为逆解初值，保证迭代从离目标最近的位形出发。
    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    try {
        if (!factory->arm_solve_->inverse_kinematic(desired_task_position_, &joint_pos_)
            || !factory->arm_solve_->inverse_velocity(joint_pos_, desired_task_velocity_, &joint_velocity_)
            || !factory->arm_solve_->inverse_dynamic(
                joint_pos_, desired_task_velocity_, desired_task_acceleration_, task_force_, &torque_)) {
            set_fault_stage("Servo solve");
            return false;
        }
    } catch (const std::exception&) {
        set_fault_stage("Servo solve");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(joint_pos_(index));
        command.velocity = static_cast<float>(joint_velocity_(index));
        command.torque   = static_cast<float>(torque_(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }
    return true;
}
