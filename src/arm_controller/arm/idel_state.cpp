#include "idel_state.hpp"
#include "arm_fsm_state_preamble.hpp"

IDELState::IDELState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    auto node = factory->node_;
    std::vector<std::string> joints;
    node->get_parameter("joints", joints);
    joint_count_ = joints.size();
    node->get_parameter("default_kp", default_kp_param_);
    node->get_parameter("default_kd", default_kd_param_);
    node->get_parameter("real_mode", real_mode_);

    const std::size_t param_capacity = std::max({joint_count_, default_kp_param_.size(), default_kd_param_.size()});
    default_kp_param_.reserve(param_capacity);
    default_kd_param_.reserve(param_capacity);
    hold_position_.resize(joint_count_);
    default_kp_.resize(joint_count_);
    default_kd_.resize(joint_count_);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        default_kp_[i] = i < default_kp_param_.size() ? static_cast<float>(default_kp_param_[i]) : 0.0f;
        default_kd_[i] = i < default_kd_param_.size() ? static_cast<float>(default_kd_param_[i]) : 0.0f;
    }

    // 基座样本参数沿用原保持态参数；idel_ff_* 是本次融合后的前馈参数。
    node->get_parameter("base_motion_topic", base_topic_);
    double timeout_seconds     = 0.1;
    double max_extrapolation_s = 0.05;
    node->get_parameter("base_state_timeout", timeout_seconds);
    node->get_parameter("inertial_hold_max_extrapolation", max_extrapolation_s);
    timeout_ns_           = static_cast<int64_t>(std::llround(std::max(0.0, timeout_seconds) * 1e9));
    max_extrapolation_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, max_extrapolation_s) * 1e9));
    node->get_parameter("idel_ff_gain", gain_);
    node->get_parameter("idel_ff_max_resonance_hz", max_resonance_hz_);
    std::vector<int64_t> mask_indices;
    node->get_parameter("idel_ff_joint_mask", mask_indices);

    mask_.assign(joint_count_, 0);
    for (const int64_t index : mask_indices) {
        if (index >= 1 && index <= static_cast<int64_t>(joint_count_)) {
            mask_[static_cast<std::size_t>(index - 1)] = 1;
        } else {
            RCLCPP_WARN(node->get_logger(), "idel_ff_joint_mask 含越界关节 %ld（有效范围 1..%zu），已忽略",
                        static_cast<long>(index), joint_count_);
        }
    }

    measured_.setZero(joint_count_);
    zero_.setZero(joint_count_);
    base_ff_torque_.setZero(joint_count_);
    gravity_torque_.setZero(joint_count_);

    status_snapshot_.feedforward.setZero(joint_count_);
    status_snapshot_.gravity.setZero(joint_count_);
    status_msg_.feedforward_torque.assign(joint_count_, 0.0);
    status_msg_.gravity_torque.assign(joint_count_, 0.0);
    status_msg_.saturation_count.assign(joint_count_, 0);

    // 重力补偿：只在构造阶段读参数与分配内存，run() 里不再碰参数（实时约束）。
    gravity_.initialize(factory, joint_count_, name.c_str());

    status_pub_ = node->create_publisher<robot_msgs::msg::IdelStatus>("~/idel_status", rclcpp::QoS(10));
    status_timer_ = node->create_wall_timer(std::chrono::milliseconds(5), [this]() { publish_status(); });
}

bool IDELState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;

    if (factory == nullptr || factory->node_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || factory->base_ff_torque_.size() != joint_count_) {
        return false;
    }

    for (std::size_t i = 0; i < hold_position_.size(); ++i) {
        hold_position_[i] = factory->state_[i].position;
    }

    safe_rearm_entry_ = factory->pending_safe_idel_entry.exchange(false, std::memory_order_acq_rel);
    rearm_count_      = 0;
    ff_enabled_       = false;
    base_ff_torque_.setZero();
    gravity_torque_.setZero();
    for (auto& value : factory->base_ff_torque_) {
        value = 0.0f;
    }
    factory->base_ff_active_.store(false, std::memory_order_relaxed);
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone),
                                    std::memory_order_relaxed);

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_snapshot_                    = StatusSample{};
        status_snapshot_.feedforward        = base_ff_torque_;
        status_snapshot_.gravity            = gravity_torque_;
        status_snapshot_.stamp_ns           = time.nanoseconds();
        status_snapshot_.valid              = true;
    }

    // 进入第一拍只做重力锁位；基座前馈需等重启用计数满足门禁。
    write_command(true);
    RCLCPP_INFO(factory->node_->get_logger(),
                "idel: hold engaged (safe_reentry=%s, ff_gain=%.3f, real_mode=%s)",
                safe_rearm_entry_ ? "yes" : "no", gain_, real_mode_ ? "yes" : "no");
    return true;
}

bool IDELState::exit(const std::string& next_state) {
    (void)next_state;
    // 脉冲只在 idel 输出：离开时清掉局部状态，轨迹态不会带着脉冲跑（docs/bugs/O21）。
    test_pulse_active_   = false;
    test_pulse_value_    = 0.0f;
    test_pulse_duration_ = 0.0;

    if (factory != nullptr) {
        base_ff_torque_.setZero();
        for (auto& value : factory->base_ff_torque_) {
            value = 0.0f;
        }
        factory->base_ff_active_.store(false, std::memory_order_relaxed);
        factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone),
                                        std::memory_order_relaxed);
    }
    return true;
}

const std::string& IDELState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty()) { // 允许切换到任何状态
        return fsm_name_;
    }

    return factory->exp_state_name;
}

bool IDELState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->command_.size() != joint_count_) {
        return false;
    }

    // 一次性力矩脉冲自检（docs/bugs/O21）：先更新，脉冲到点后本周期即回到保持值。
    update_test_torque_pulse(time);

    const int64_t now_ns = time.nanoseconds();
    if (real_mode_) {
        ff_enabled_   = false;
        rearm_count_  = 0;
        write_command(true);
        cache_status(false, false, 0.0, 0.0, now_ns);
        return true;
    }

    BaseSample sample;
    if (!read_latest_base_sample(&sample) || sample.stamp_ns <= 0) {
        if (!no_source_logged_) {
            RCLCPP_INFO(factory->node_->get_logger(),
                        "idel: no /base_motion_state samples; base feedforward stays off (gravity hold only)");
            no_source_logged_ = true;
        }
        ff_enabled_  = false;
        rearm_count_ = 0;
        write_command(true);
        cache_status(false, false, 0.0, 0.0, now_ns);
        return true;
    }

    const int64_t age_ns = now_ns - sample.stamp_ns;
    if (age_ns > timeout_ns_ || age_ns < -timeout_ns_) {
        RCLCPP_WARN_THROTTLE(factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleSlow,
                             "idel: base state stale %.1f ms (timeout %.0f ms); feedforward off, gravity hold continues",
                             static_cast<double>(age_ns) / 1e6, static_cast<double>(timeout_ns_) / 1e6);
        ff_enabled_  = false;
        rearm_count_ = 0;
        write_command(true);
        cache_status(false, false, 0.0, 0.0, now_ns);
        return true;
    }

    const BaseSample state = arm_controller::extrapolate_base_motion(sample, now_ns, max_extrapolation_ns_);
    const Eigen::Matrix3d rotation_world_to_base = state.orientation.toRotationMatrix().transpose();
    const Eigen::Vector3d linear_accel  = rotation_world_to_base * state.linear_acceleration;
    const Eigen::Vector3d angular_vel   = rotation_world_to_base * state.angular_velocity;
    const Eigen::Vector3d angular_accel = rotation_world_to_base * state.angular_acceleration;
    if (!linear_accel.allFinite() || !angular_vel.allFinite() || !angular_accel.allFinite()) {
        RCLCPP_WARN_THROTTLE(factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleSlow,
                             "idel: base motion sample contains non-finite values; feedforward off this cycle");
        ff_enabled_  = false;
        rearm_count_ = 0;
        write_command(true);
        cache_status(true, false, 0.0, 0.0, now_ns);
        return true;
    }

    const double linear_norm  = linear_accel.norm();
    const double angular_norm = angular_accel.norm();
    if (!ff_enabled_) {
        const bool low_accel = linear_norm < kIdleFfRearmLinearAccel && angular_norm < kIdleFfRearmAngularAccel;
        if (!safe_rearm_entry_ || low_accel) {
            ++rearm_count_;
        } else {
            rearm_count_ = 0;
        }
        ff_enabled_ = rearm_count_ >= kIdleFfRearmSamples;
    }

    if (ff_enabled_) {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            measured_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
        const bool ff_ok = factory->model_->base_motion_torque(
            measured_, linear_accel, angular_vel, angular_accel, &base_ff_torque_);
        if (!ff_ok) {
            base_ff_torque_.setZero();
            RCLCPP_WARN_THROTTLE(factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleSlow,
                                 "idel: base motion torque solve failed; feedforward off this cycle");
        } else {
            for (Eigen::Index i = 0; i < base_ff_torque_.size(); ++i) {
                base_ff_torque_(i) = mask_[static_cast<std::size_t>(i)] ? gain_ * base_ff_torque_(i) : 0.0;
            }
            if (!base_ff_torque_.allFinite()) {
                base_ff_torque_.setZero();
            }
        }
        write_command(!ff_ok);
        cache_status(true, ff_ok, linear_norm, angular_norm, now_ns);
    } else {
        write_command(true);
        cache_status(true, false, linear_norm, angular_norm, now_ns);
    }

    return true;
}

bool IDELState::read_latest_base_sample(BaseSample* sample) {
    if (sample == nullptr || factory == nullptr || factory->base_motion_ == nullptr) {
        return false;
    }
    BaseSample fresh;
    if (factory->base_motion_->copy_latest(&fresh)) {
        if (fresh.stamp_ns > last_base_.stamp_ns) {
            last_base_ = fresh;
        }
    } else if (!factory->base_motion_->ready()) {
        return false;
    }
    *sample = last_base_;
    return sample->stamp_ns > 0;
}

void IDELState::write_command(bool frozen) {
    if (factory == nullptr || factory->command_.size() != joint_count_
        || hold_position_.size() != joint_count_ || default_kp_.size() != joint_count_
        || default_kd_.size() != joint_count_ || factory->base_ff_torque_.size() != joint_count_) {
        return;
    }

    if (frozen) {
        base_ff_torque_.setZero();
    }

    // 重力前馈不含 test_torque，后者只叠加到 command.torque。
    gravity_.refresh(factory, joint_count_, fsm_name_.c_str());
    for (std::size_t i = 0; i < joint_count_; ++i) {
        auto& command    = factory->command_[i];
        command.position = hold_position_[i];
        command.velocity = 0.0f;
        command.torque   = gravity_.torque(i);
        gravity_torque_(static_cast<Eigen::Index>(i)) = command.torque;
        if (test_pulse_active_ && i == test_pulse_index_) {
            command.torque += test_pulse_value_;
        }
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
        factory->base_ff_torque_[i] = frozen ? 0.0f : static_cast<float>(base_ff_torque_(static_cast<Eigen::Index>(i)));
    }
    factory->base_ff_active_.store(!frozen, std::memory_order_relaxed);
    factory->base_ff_channel_.store(
        static_cast<int>(frozen ? FSMArmControlFactory::BaseFfChannel::kNone : FSMArmControlFactory::BaseFfChannel::kIdle),
        std::memory_order_relaxed);
}

void IDELState::cache_status(bool base_state_valid, bool feedforward_active, double linear_accel_norm,
                             double angular_accel_norm, int64_t stamp_ns) {
    std::unique_lock<std::mutex> lock(status_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return;
    }
    status_snapshot_.feedforward             = base_ff_torque_;
    status_snapshot_.gravity                 = gravity_torque_;
    status_snapshot_.base_state_valid        = base_state_valid;
    status_snapshot_.feedforward_active      = feedforward_active;
    status_snapshot_.base_linear_accel_norm  = linear_accel_norm;
    status_snapshot_.base_angular_accel_norm = angular_accel_norm;
    status_snapshot_.stamp_ns                = stamp_ns;
    status_snapshot_.valid                   = true;
}

void IDELState::publish_status() {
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

    status_msg_.header.stamp = rclcpp::Time(snapshot.stamp_ns);
    status_msg_.feedforward_torque.resize(joint_count_);
    status_msg_.gravity_torque.resize(joint_count_);
    status_msg_.saturation_count.resize(joint_count_);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        status_msg_.feedforward_torque[i] =
            i < static_cast<std::size_t>(snapshot.feedforward.size()) ? snapshot.feedforward(index) : 0.0;
        status_msg_.gravity_torque[i] =
            i < static_cast<std::size_t>(snapshot.gravity.size()) ? snapshot.gravity(index) : 0.0;
        status_msg_.saturation_count[i] = i < factory->base_ff_saturation_count_.size()
                                              ? factory->base_ff_saturation_count_[i].load(std::memory_order_relaxed)
                                              : 0;
    }
    status_msg_.base_state_valid        = snapshot.base_state_valid;
    status_msg_.feedforward_active      = snapshot.feedforward_active;
    status_msg_.base_ff_gain            = gain_;
    status_msg_.max_resonance_hz        = max_resonance_hz_;
    status_msg_.base_linear_accel_norm  = snapshot.base_linear_accel_norm;
    status_msg_.base_angular_accel_norm = snapshot.base_angular_accel_norm;
    status_pub_->publish(status_msg_);
}

void IDELState::update_test_torque_pulse(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    // 脉冲进行中：只判是否到点。到点后立刻清零，本周期写回保持值。
    if (test_pulse_active_) {
        const double elapsed = (time - test_pulse_start_).seconds();
        if (elapsed < test_pulse_duration_) {
            return;
        }
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "idel test torque pulse finished: joint%zu %+.3f N·m for %.0f ms (elapsed %.3f s); back to the hold value",
            test_pulse_index_ + 1, static_cast<double>(test_pulse_value_), test_pulse_duration_ * 1e3, elapsed);
        test_pulse_active_   = false;
        test_pulse_value_    = 0.0f;
        test_pulse_duration_ = 0.0;
        factory->test_torque.value.store(0.0, std::memory_order_relaxed);
        factory->test_torque.duration.store(0.0, std::memory_order_relaxed);
        return;
    }

    const int joint = factory->test_torque.joint.load(std::memory_order_relaxed);
    if (joint <= 0) {
        return; // 没有请求
    }
    const double value    = factory->test_torque.value.load(std::memory_order_relaxed);
    const double duration = factory->test_torque.duration.load(std::memory_order_relaxed);
    const int64_t armed   = factory->test_torque.armed_ns.load(std::memory_order_relaxed);

    // 三个参数可能分三次写进来：任何一项还没就位就继续等，不报错。
    if (!std::isfinite(value) || value == 0.0 || !std::isfinite(duration) || duration <= 0.0) {
        return;
    }

    // 过期作废：参数写好后隔很久才切回 idel 时，绝不能再给一脚（docs/bugs/O21）。
    const double armed_age = static_cast<double>(time.nanoseconds() - armed) * 1e-9;
    if (armed <= 0 || std::fabs(armed_age) > kTestTorqueArmTimeout) {
        factory->test_torque.joint.store(0, std::memory_order_relaxed);
        factory->test_torque.armed_ns.store(0, std::memory_order_relaxed);
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "idel test torque request discarded: armed %.1f s ago (limit %.0f s); set test_torque_joint again to re-arm",
            armed_age, kTestTorqueArmTimeout);
        return;
    }

    if (static_cast<std::size_t>(joint) > joint_count_ || std::fabs(value) > kMaxTestTorque
        || duration > kMaxTestPulseDuration) {
        factory->test_torque.joint.store(0, std::memory_order_relaxed);
        factory->test_torque.armed_ns.store(0, std::memory_order_relaxed);
        RCLCPP_ERROR(
            factory->node_->get_logger(),
            "idel test torque request rejected: joint=%d (max %zu), |value|=%.3f N·m (max %.1f), duration=%.3f s (max %.1f)",
            joint, joint_count_, std::fabs(value), kMaxTestTorque, duration, kMaxTestPulseDuration);
        return;
    }

    // 消费请求：joint 清零代表「已取走」，value/duration 留到脉冲结束时再清。
    factory->test_torque.joint.store(0, std::memory_order_relaxed);
    test_pulse_active_   = true;
    test_pulse_index_    = static_cast<std::size_t>(joint - 1);
    test_pulse_value_    = static_cast<float>(value);
    test_pulse_duration_ = duration;
    test_pulse_start_    = time;
    RCLCPP_WARN(
        factory->node_->get_logger(),
        "idel test torque pulse: joint%d %+.3f N·m for %.0f ms (URDF sign); watch whether /joint_states q%d moves %s; "
        "base FF background=%s. This is a deliberate debug pulse — keep the E-stop within reach",
        joint, value, duration * 1e3, joint, value > 0.0 ? "in the positive direction" : "in the negative direction",
        factory->base_ff_active_.load(std::memory_order_relaxed) ? "on" : "off");
}
