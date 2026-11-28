#include "arm_base_motion/base_motion_plugin.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <string>

#include <pluginlib/class_list_macros.hpp>

namespace arm_base_motion
{

namespace
{

constexpr double kPi = 3.14159265358979323846;
constexpr double kTwoPi = 6.283185307179586476925286766559;
constexpr double kDegToRad = kPi / 180.0;

/// 插件参数名带 mujoco_plugins.<sub_namespace>. 前缀，与上游插件保持同一约定。
std::string namespaced_param_name(const rclcpp::Node::SharedPtr& node, const std::string& name) {
    const std::string sub_namespace = node->get_sub_namespace();
    return sub_namespace.empty() ? name : ("mujoco_plugins." + sub_namespace + "." + name);
}

template <typename T>
T declare_or_get(const rclcpp::Node::SharedPtr& node, const std::string& name, const T& default_value) {
    const std::string full_name = namespaced_param_name(node, name);
    if (!node->has_parameter(full_name)) {
        node->declare_parameter(full_name, default_value);
    }
    return node->get_parameter(full_name).get_value<T>();
}

/// 解析 "x:0.15" / "yaw:15" 这类段描述。
bool parse_segment(const std::string& text, int* axis, double* target) {
    const std::size_t colon = text.find(':');
    if (colon == std::string::npos) {
        return false;
    }
    std::string key = text.substr(0, colon);
    while (!key.empty() && std::isspace(static_cast<unsigned char>(key.front()))) {
        key.erase(key.begin());
    }
    while (!key.empty() && std::isspace(static_cast<unsigned char>(key.back()))) {
        key.pop_back();
    }
    try {
        *target = std::stod(text.substr(colon + 1));
    } catch (const std::exception&) {
        return false;
    }
    if (key == "x") {
        *axis = 0;
    } else if (key == "y") {
        *axis = 1;
    } else if (key == "yaw") {
        *axis = 2;
    } else {
        return false;
    }
    return true;
}

} // namespace

bool BaseMotionPlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) {
    node_   = node;
    logger_ = node->get_logger().get_child(node->get_sub_namespace());
    model_  = model;

    if (node_ == nullptr || model_ == nullptr || data == nullptr) {
        RCLCPP_ERROR(logger_, "BaseMotionPlugin init called with null node/model/data");
        return false;
    }

    const std::string body_name = declare_or_get<std::string>(node_, "body", "");
    if (body_name.empty()) {
        RCLCPP_ERROR(logger_, "BaseMotionPlugin requires the 'body' parameter (MJCF body with mocap=\"true\")");
        return false;
    }

    const int body_id = mj_name2id(model_, mjOBJ_BODY, body_name.c_str());
    if (body_id < 0) {
        RCLCPP_ERROR(logger_, "body '%s' not found in the MuJoCo model", body_name.c_str());
        return false;
    }

    mocap_id_ = model_->body_mocapid[body_id];
    if (mocap_id_ < 0) {
        RCLCPP_ERROR(
            logger_, "body '%s' is not a mocap body; BaseMotionPlugin drives a kinematic base "
                     "(add mocap=\"true\" to the body and use the generated MJCF)",
            body_name.c_str());
        return false;
    }
    base_body_id_ = body_id;

    // 初始位姿作为轨迹零点：z 与 roll/pitch 全程不变，只有 x/y/yaw 随轨迹变化。
    init_time_ = data->time;
    x0_        = data->mocap_pos[3 * mocap_id_ + 0];
    y0_        = data->mocap_pos[3 * mocap_id_ + 1];
    z0_        = data->mocap_pos[3 * mocap_id_ + 2];
    const double qw = data->mocap_quat[4 * mocap_id_ + 0];
    const double qx = data->mocap_quat[4 * mocap_id_ + 1];
    const double qy = data->mocap_quat[4 * mocap_id_ + 2];
    const double qz = data->mocap_quat[4 * mocap_id_ + 3];
    yaw0_           = std::atan2(2.0 * (qw * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz));

    start_delay_ = declare_or_get<double>(node_, "start_delay", 5.0);
    if (start_delay_ < 0.0) {
        RCLCPP_WARN(logger_, "start_delay=%.2f s is negative; clamped to 0", start_delay_);
        start_delay_ = 0.0;
    }

    // ---- 轨迹选择 ----
    const std::string profile = declare_or_get<std::string>(node_, "profile", "sine");
    if (profile == "sine") {
        profile_ = Profile::kSine;
    } else if (profile == "chirp") {
        profile_ = Profile::kChirp;
    } else if (profile == "trapezoid") {
        profile_ = Profile::kTrapezoid;
    } else {
        RCLCPP_ERROR(logger_, "unknown profile '%s' (expected sine / chirp / trapezoid)", profile.c_str());
        return false;
    }

    if (profile_ == Profile::kSine) {
        x_amplitude_   = declare_or_get<double>(node_, "x_amplitude", 0.0);
        x_frequency_   = declare_or_get<double>(node_, "x_frequency", 0.0);
        x_phase_       = declare_or_get<double>(node_, "x_phase", 0.0);
        y_amplitude_   = declare_or_get<double>(node_, "y_amplitude", 0.0);
        y_frequency_   = declare_or_get<double>(node_, "y_frequency", 0.0);
        y_phase_       = declare_or_get<double>(node_, "y_phase", 0.0);
        yaw_amplitude_ = declare_or_get<double>(node_, "yaw_amplitude_deg", 0.0) * kDegToRad;
        yaw_frequency_ = declare_or_get<double>(node_, "yaw_frequency", 0.0);
        yaw_phase_     = declare_or_get<double>(node_, "yaw_phase", 0.0);
    } else if (profile_ == Profile::kChirp) {
        const std::string axis = declare_or_get<std::string>(node_, "chirp_axis", "x");
        if (axis == "x") {
            chirp_axis_ = 0;
        } else if (axis == "y") {
            chirp_axis_ = 1;
        } else if (axis == "yaw") {
            chirp_axis_ = 2;
        } else {
            RCLCPP_ERROR(logger_, "chirp_axis must be x / y / yaw, got '%s'", axis.c_str());
            return false;
        }
        chirp_start_hz_   = declare_or_get<double>(node_, "chirp_start_hz", 2.0);
        chirp_end_hz_     = declare_or_get<double>(node_, "chirp_end_hz", 12.0);
        chirp_duration_   = declare_or_get<double>(node_, "chirp_duration", 15.0);
        chirp_amplitude_  = declare_or_get<double>(node_, "chirp_amplitude", 0.0005);
        chirp_envelope_   = declare_or_get<double>(node_, "chirp_envelope", 0.5);
        if (chirp_axis_ == 2) {
            chirp_amplitude_ *= kDegToRad;
        }
        if (chirp_envelope_ < 0.0 || 2.0 * chirp_envelope_ > chirp_duration_) {
            RCLCPP_WARN(logger_, "chirp_envelope=%.2f s 不合理，改为 0", chirp_envelope_);
            chirp_envelope_ = 0.0;
        }
        if (!(chirp_start_hz_ > 0.0) || !(chirp_end_hz_ > chirp_start_hz_) || !(chirp_duration_ > 0.0)
            || !(chirp_amplitude_ > 0.0)) {
            RCLCPP_ERROR(logger_, "invalid chirp parameters (need 0 < f0 < f1, T > 0, A > 0)");
            return false;
        }
        // 扫频结束后的保持位置（速度/加速度为 0）。
        chirp_end_state_ = evaluate_chirp(chirp_duration_);
    } else {
        trapezoid_accel_              = declare_or_get<double>(node_, "trapezoid_accel", 0.75);
        trapezoid_cruise_velocity_    = declare_or_get<double>(node_, "trapezoid_cruise_velocity", 0.15);
        trapezoid_yaw_accel_          = declare_or_get<double>(node_, "trapezoid_yaw_accel", 0.5);
        trapezoid_yaw_cruise_velocity_ = declare_or_get<double>(node_, "trapezoid_yaw_cruise_velocity", 0.2);
        trapezoid_pause_              = declare_or_get<double>(node_, "trapezoid_pause", 3.0);
        trapezoid_repeats_            = declare_or_get<int>(node_, "trapezoid_repeats", 1);
        const auto segments           = declare_or_get<std::vector<std::string>>(
            node_, "trapezoid_segments", std::vector<std::string>{});
        if (segments.empty()) {
            RCLCPP_ERROR(logger_, "profile=trapezoid requires a non-empty trapezoid_segments list");
            return false;
        }
        if (!(trapezoid_accel_ > 0.0) || !(trapezoid_cruise_velocity_ > 0.0) || !(trapezoid_yaw_accel_ > 0.0)
            || !(trapezoid_yaw_cruise_velocity_ > 0.0) || trapezoid_pause_ < 0.0 || trapezoid_repeats_ < 1) {
            RCLCPP_ERROR(logger_, "invalid trapezoid parameters");
            return false;
        }
        build_trapezoid(segments);
        if (moves_.empty()) {
            RCLCPP_ERROR(logger_, "trapezoid_segments produced no moves");
            return false;
        }
    }

    const std::string topic = declare_or_get<std::string>(node_, "topic", robot_msgs::contracts::kBaseMotionStateTopic);
    publisher_ = std::make_unique<realtime_tools::RealtimePublisher<robot_msgs::msg::BaseMotionState>>(
        node_->create_publisher<robot_msgs::msg::BaseMotionState>(topic, rclcpp::QoS(rclcpp::KeepLast(5))));

    // ---- 末端相对基座真值话题 ----
    publish_tip_      = declare_or_get<bool>(node_, "publish_tip", true);
    tip_topic_        = declare_or_get<std::string>(node_, "tip_topic", "/base_ff_tip_state");
    tip_site_name_    = declare_or_get<std::string>(node_, "tip_site", "ee_site");
    base_body_name_   = declare_or_get<std::string>(node_, "base_body", robot_msgs::contracts::kBaseFrame);
    if (publish_tip_) {
        tip_site_id_ = mj_name2id(model_, mjOBJ_SITE, tip_site_name_.c_str());
        if (tip_site_id_ < 0) {
            RCLCPP_WARN(
                logger_, "tip site '%s' not found; tip-state topic disabled", tip_site_name_.c_str());
            publish_tip_ = false;
        } else {
            tip_publisher_ = std::make_unique<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>>(
                node_->create_publisher<geometry_msgs::msg::PoseStamped>(
                    tip_topic_, rclcpp::QoS(rclcpp::KeepLast(5))));
        }
    }

    RCLCPP_INFO(
        logger_,
        "BaseMotionPlugin initialised on mocap body '%s' (mocap id %d, initial pose %.3f, %.3f, %.3f). topic='%s', "
        "profile='%s', start_delay=%.1f s",
        body_name.c_str(), mocap_id_, x0_, y0_, z0_, topic.c_str(), profile.c_str(), start_delay_);
    if (profile_ == Profile::kSine) {
        RCLCPP_INFO(
            logger_, "sine: x %.3f m @ %.3f Hz (phase %.2f), y %.3f m @ %.3f Hz (phase %.2f), yaw %.2f deg @ %.3f Hz",
            x_amplitude_, x_frequency_, x_phase_, y_amplitude_, y_frequency_, y_phase_,
            yaw_amplitude_ / kDegToRad, yaw_frequency_);
    } else if (profile_ == Profile::kChirp) {
        RCLCPP_INFO(
            logger_, "chirp: axis %d, %.3f -> %.3f Hz over %.1f s, amplitude %.6f (m or rad)",
            chirp_axis_, chirp_start_hz_, chirp_end_hz_, chirp_duration_, chirp_amplitude_);
    } else {
        RCLCPP_INFO(
            logger_, "trapezoid: %zu moves x %d repeats, accel %.3f, cruise %.3f, pause %.2f s, duration %.2f s",
            moves_.size() / static_cast<std::size_t>(trapezoid_repeats_), trapezoid_repeats_, trapezoid_accel_,
            trapezoid_cruise_velocity_, trapezoid_pause_, moves_.back().t_begin + moves_.back().t_total + moves_.back().pause);
    }
    if (publish_tip_) {
        RCLCPP_INFO(logger_, "tip truth: topic='%s', site='%s', base='%s'", tip_topic_.c_str(),
                    tip_site_name_.c_str(), base_body_name_.c_str());
    }

    // ---- 基座加速度 → 连杆等效惯性载荷 ----
    // mocap 基座没有速度/加速度状态，不加这一项时柔性关节完全感受不到基座运动。
    inject_inertial_loads_ = declare_or_get<bool>(node_, "inject_inertial_loads", false);
    if (inject_inertial_loads_) {
        double total_mass = 0.0;
        for (int body = 1; body < model_->nbody; ++body) {
            if (body == base_body_id_) {
                continue;
            }
            if (model_->body_mass[body] > 0.01) {
                load_body_ids_.push_back(body);
                total_mass += model_->body_mass[body];
            }
        }
        RCLCPP_INFO(
            logger_, "inject_inertial_loads: %zu bodies, total mass %.3f kg (mocap base acts as prescribed motion)",
            load_body_ids_.size(), total_mass);
    }

    // ---- 串联弹性关节的位置/速度 ----
    // 电机侧 joint_states 看不到弹簧形变；标定必须直接量 joint{i}_elastic 才能把
    // 柔性模态从 PD 闭环响应里分离出来（否则扫频峰会被 ~3 Hz 的 PD 极点主导）。
    publish_elastic_joints_ = declare_or_get<bool>(node_, "publish_elastic_joints", true);
    if (publish_elastic_joints_) {
        for (int joint = 0; joint < model_->njnt; ++joint) {
            const char* name = mj_id2name(model_, mjOBJ_JOINT, joint);
            if (name == nullptr) {
                continue;
            }
            const std::string joint_name(name);
            static const std::string kSuffix = "_elastic";
            if (joint_name.size() <= kSuffix.size()
                || joint_name.compare(joint_name.size() - kSuffix.size(), kSuffix.size(), kSuffix) != 0) {
                continue;
            }
            elastic_joint_names_.push_back(joint_name);
            elastic_qpos_adr_.push_back(model_->jnt_qposadr[joint]);
            elastic_qvel_adr_.push_back(model_->jnt_dofadr[joint]);
        }
        if (!elastic_joint_names_.empty()) {
            elastic_joint_topic_ = declare_or_get<std::string>(node_, "elastic_joint_topic", "/base_ff_elastic_joints");
            elastic_publisher_ = std::make_unique<
                realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>>(
                node_->create_publisher<sensor_msgs::msg::JointState>(
                    elastic_joint_topic_, rclcpp::QoS(rclcpp::KeepLast(5))));
            elastic_publisher_->msg_.name = elastic_joint_names_;
            elastic_publisher_->msg_.position.assign(elastic_joint_names_.size(), 0.0);
            elastic_publisher_->msg_.velocity.assign(elastic_joint_names_.size(), 0.0);
            std::string names;
            for (const auto& name : elastic_joint_names_) {
                names += (names.empty() ? "" : ",") + name;
            }
            RCLCPP_INFO(
                logger_, "elastic joints: topic='%s', joints=[%s]", elastic_joint_topic_.c_str(), names.c_str());
        }
    }

    // 先把基座钉在初始位姿：延时阶段基座不动，也不让重力把自由基座拉下去。
    write_state(data, MotionState{});
    return true;
}

void BaseMotionPlugin::build_trapezoid(const std::vector<std::string>& segments) {
    moves_.clear();
    double current_x = 0.0;
    double current_y = 0.0;
    double current_yaw = 0.0;

    for (int repeat = 0; repeat < trapezoid_repeats_; ++repeat) {
        for (const auto& text : segments) {
            int axis = 0;
            double target = 0.0;
            if (!parse_segment(text, &axis, &target)) {
                RCLCPP_WARN(logger_, "skip malformed trapezoid segment '%s' (expected x:VALUE / y:VALUE / yaw:VALUE)",
                            text.c_str());
                continue;
            }
            if (axis == 2) {
                target *= kDegToRad;
            }
            double& current = (axis == 0) ? current_x : (axis == 1 ? current_y : current_yaw);
            const double start = current;
            const double delta = target - current;
            current = target;
            append_move(axis, start, delta, trapezoid_pause_);
        }
    }
}

void BaseMotionPlugin::append_move(int axis, double start, double delta, double pause) {
    if (std::abs(delta) < 1e-12) {
        return;
    }

    Move move;
    move.axis  = axis;
    move.start = start;
    move.pause = pause;
    const double accel = (axis == 2) ? trapezoid_yaw_accel_ : trapezoid_accel_;
    const double v_max = (axis == 2) ? trapezoid_yaw_cruise_velocity_ : trapezoid_cruise_velocity_;
    const double sign  = (delta >= 0.0) ? 1.0 : -1.0;
    const double dist  = std::abs(delta);

    double t_acc = v_max / accel;
    double v_peak = v_max;
    if (0.5 * accel * t_acc * t_acc * 2.0 >= dist) {
        // 距离太短，升不到巡航速度：三角形速度曲线。
        t_acc  = std::sqrt(dist / accel);
        v_peak = accel * t_acc;
        move.t_cruise = 0.0;
        move.t_total  = 2.0 * t_acc;
    } else {
        move.t_cruise = (dist - accel * t_acc * t_acc) / v_max;
        move.t_total  = 2.0 * t_acc + move.t_cruise;
    }

    move.delta   = delta;
    move.accel   = sign * accel;
    move.v_peak  = sign * v_peak;
    move.t_acc   = t_acc;
    move.t_begin = moves_.empty() ? 0.0 : (moves_.back().t_begin + moves_.back().t_total + moves_.back().pause);
    moves_.push_back(move);
}

BaseMotionPlugin::MotionState BaseMotionPlugin::evaluate_sine(double tau) const {
    MotionState motion;

    const double wx = kTwoPi * x_frequency_;
    const double wy = kTwoPi * y_frequency_;
    const double wz = kTwoPi * yaw_frequency_;

    // 每条轴都减去 sin(φ)：保证 τ = 0 时位移为 0（基座从初始位形连续起步），
    // 否则非零相位会在 start_delay 到期的那一拍给出一个位置阶跃（实测 10 cm）。
    motion.x         = x_amplitude_ * (std::sin(wx * tau + x_phase_) - std::sin(x_phase_));
    motion.vx        = x_amplitude_ * wx * std::cos(wx * tau + x_phase_);
    motion.ax        = -x_amplitude_ * wx * wx * std::sin(wx * tau + x_phase_);

    motion.y         = y_amplitude_ * (std::sin(wy * tau + y_phase_) - std::sin(y_phase_));
    motion.vy        = y_amplitude_ * wy * std::cos(wy * tau + y_phase_);
    motion.ay        = -y_amplitude_ * wy * wy * std::sin(wy * tau + y_phase_);

    motion.yaw       = yaw_amplitude_ * (std::sin(wz * tau + yaw_phase_) - std::sin(yaw_phase_));
    motion.yaw_rate  = yaw_amplitude_ * wz * std::cos(wz * tau + yaw_phase_);
    motion.yaw_accel = -yaw_amplitude_ * wz * wz * std::sin(wz * tau + yaw_phase_);

    return motion;
}

BaseMotionPlugin::MotionState BaseMotionPlugin::evaluate_chirp(double tau) const {
    MotionState motion;
    if (tau > chirp_duration_) {
        // 扫频结束后保持末位置：位移停在末值，速度/加速度为 0。
        switch (chirp_axis_) {
            case 0:
                motion.x = chirp_end_state_.x;
                break;
            case 1:
                motion.y = chirp_end_state_.y;
                break;
            default:
                motion.yaw = chirp_end_state_.yaw;
                break;
        }
        return motion;
    }

    const double k = (chirp_end_hz_ - chirp_start_hz_) / chirp_duration_;
    const double omega = kTwoPi * (chirp_start_hz_ + k * tau);
    const double omega_dot = kTwoPi * k;
    const double phase = kTwoPi * (chirp_start_hz_ * tau + 0.5 * k * tau * tau);

    // 首尾半余弦包络：位移/速度/加速度从 0 连续起步、回到 0 结束，避免扫频起止的
    // 阶跃把宽带能量混进标定；扫频结束后的余振来自扫频过程本身。
    double envelope = 1.0;
    double envelope_dot = 0.0;
    double envelope_ddot = 0.0;
    if (chirp_envelope_ > 0.0) {
        const double inv = 1.0 / chirp_envelope_;
        if (tau < chirp_envelope_) {
            const double u = kPi * tau * inv;
            envelope = 0.5 * (1.0 - std::cos(u));
            envelope_dot = 0.5 * kPi * inv * std::sin(u);
            envelope_ddot = 0.5 * kPi * inv * kPi * inv * std::cos(u);
        } else if (tau > chirp_duration_ - chirp_envelope_) {
            const double u = kPi * (chirp_duration_ - tau) * inv;
            envelope = 0.5 * (1.0 - std::cos(u));
            envelope_dot = -0.5 * kPi * inv * std::sin(u);
            envelope_ddot = 0.5 * kPi * inv * kPi * inv * std::cos(u);
        }
    }

    const double amplitude = chirp_amplitude_ * envelope;
    const double amplitude_dot = chirp_amplitude_ * envelope_dot;
    const double amplitude_ddot = chirp_amplitude_ * envelope_ddot;
    const double sin_phase = std::sin(phase);
    const double cos_phase = std::cos(phase);
    const double displacement = amplitude * sin_phase;
    const double velocity = amplitude_dot * sin_phase + amplitude * omega * cos_phase;
    const double accel = amplitude_ddot * sin_phase + 2.0 * amplitude_dot * omega * cos_phase
                         + amplitude * omega_dot * cos_phase - amplitude * omega * omega * sin_phase;

    switch (chirp_axis_) {
        case 0:
            motion.x  = displacement;
            motion.vx = velocity;
            motion.ax = accel;
            break;
        case 1:
            motion.y  = displacement;
            motion.vy = velocity;
            motion.ay = accel;
            break;
        default:
            motion.yaw       = displacement;
            motion.yaw_rate  = velocity;
            motion.yaw_accel = accel;
            break;
    }
    return motion;
}

BaseMotionPlugin::MotionState BaseMotionPlugin::evaluate_trapezoid(double tau) const {
    MotionState motion;
    for (const auto& move : moves_) {
        if (tau < move.t_begin) {
            break;
        }
        const double local = tau - move.t_begin;
        double value = 0.0;
        double velocity = 0.0;
        double accel = 0.0;
        if (local <= move.t_acc) {
            accel = move.accel;
            velocity = move.accel * local;
            value = 0.5 * move.accel * local * local;
        } else if (local <= move.t_acc + move.t_cruise) {
            accel = 0.0;
            velocity = move.v_peak;
            value = 0.5 * move.accel * move.t_acc * move.t_acc + move.v_peak * (local - move.t_acc);
        } else if (local <= move.t_total) {
            const double td = local - move.t_acc - move.t_cruise;
            accel = -move.accel;
            velocity = move.v_peak - move.accel * td;
            value = 0.5 * move.accel * move.t_acc * move.t_acc + move.v_peak * move.t_cruise
                    + move.v_peak * td - 0.5 * move.accel * td * td;
        } else {
            accel = 0.0;
            velocity = 0.0;
            value = move.delta;
        }
        // 段起点 + 本段相对位移 = 绝对位置。moves_ 按时间排列、每段只改一个轴，
        // 未开始的段直接 break，未触及的轴保留上一段结束时的值。
        switch (move.axis) {
            case 0:
                motion.x  = move.start + value;
                motion.vx = velocity;
                motion.ax = accel;
                break;
            case 1:
                motion.y  = move.start + value;
                motion.vy = velocity;
                motion.ay = accel;
                break;
            default:
                motion.yaw       = move.start + value;
                motion.yaw_rate  = velocity;
                motion.yaw_accel = accel;
                break;
        }
    }
    return motion;
}

BaseMotionPlugin::MotionState BaseMotionPlugin::evaluate(double tau) const {
    switch (profile_) {
        case Profile::kSine:
            return evaluate_sine(tau);
        case Profile::kChirp:
            return evaluate_chirp(tau);
        case Profile::kTrapezoid:
            return evaluate_trapezoid(tau);
    }
    return MotionState{};
}

void BaseMotionPlugin::write_state(mjData* data, const MotionState& motion) const {
    if (data == nullptr || mocap_id_ < 0) {
        return;
    }

    const double yaw                    = yaw0_ + motion.yaw;
    data->mocap_pos[3 * mocap_id_ + 0]  = x0_ + motion.x;
    data->mocap_pos[3 * mocap_id_ + 1]  = y0_ + motion.y;
    data->mocap_pos[3 * mocap_id_ + 2]  = z0_;
    // 绕 world z 轴 yaw：四元数 (w, x, y, z)。
    data->mocap_quat[4 * mocap_id_ + 0] = std::cos(0.5 * yaw);
    data->mocap_quat[4 * mocap_id_ + 1] = 0.0;
    data->mocap_quat[4 * mocap_id_ + 2] = 0.0;
    data->mocap_quat[4 * mocap_id_ + 3] = std::sin(0.5 * yaw);
}

void BaseMotionPlugin::pre_step(mjData* data) {
    if (data == nullptr || mocap_id_ < 0) {
        return;
    }

    // τ = max(0, t − start_delay)：延时阶段停在轨迹零点（初始位姿），位置/速度都连续。
    const double tau = std::max(0.0, data->time - init_time_ - start_delay_);
    const MotionState motion = evaluate(tau);
    write_state(data, motion);
    apply_inertial_loads(data, motion);
}

void BaseMotionPlugin::apply_inertial_loads(mjData* data, const MotionState& motion) const {
    if (data == nullptr || !inject_inertial_loads_ || load_body_ids_.empty()) {
        return;
    }

    // base 系（world 系）原点的加速度/角速度/角加速度；基座只有 x/y 平移与 yaw，
    // 所以 ω = (0,0,ωz)、α = (0,0,αz)。质心位置用上一物理步的 xipos（滞后一个
    // 2 ms 步长，基座在该步内位移 < 0.3 mm，可忽略）。
    const double ax = motion.ax;
    const double ay = motion.ay;
    const double wz = motion.yaw_rate;
    const double alz = motion.yaw_accel;
    const double bx = data->mocap_pos[3 * mocap_id_ + 0];
    const double by = data->mocap_pos[3 * mocap_id_ + 1];
    const double bz = data->mocap_pos[3 * mocap_id_ + 2];

    for (const int body : load_body_ids_) {
        const double mass = model_->body_mass[body];
        if (!(mass > 0.0)) {
            continue;
        }
        const double* com = &data->xipos[3 * body];
        const double rx = com[0] - bx;
        const double ry = com[1] - by;
        const double rz = com[2] - bz;

        // α × r + ω × (ω × r)，ω/α 都沿 world z。
        const double acx = ax - alz * ry - wz * wz * rx;
        const double acy = ay + alz * rx - wz * wz * ry;
        const double acz = 0.0;

        data->xfrc_applied[6 * body + 0] = -mass * acx;
        data->xfrc_applied[6 * body + 1] = -mass * acy;
        data->xfrc_applied[6 * body + 2] = -mass * acz;
        // 转动惯性载荷（-(I α + ω×Iω)）在本基座运动（ω < 0.3 rad/s、α < 0.5 rad/s²）
        // 下比平移项小两个数量级以上，这里只注入平移项；控制器 FF 仍保留角加速度项，
        // 它是前馈对「yaw 不静默丢失」的验证，不依赖注入端完全复现。
        data->xfrc_applied[6 * body + 3] = 0.0;
        data->xfrc_applied[6 * body + 4] = 0.0;
        data->xfrc_applied[6 * body + 5] = 0.0;
    }
}

void BaseMotionPlugin::update(const mjModel* /*model*/, mjData* data) {
    if (data == nullptr) {
        return;
    }

    const double tau         = std::max(0.0, data->time - init_time_ - start_delay_);
    const MotionState motion = evaluate(tau);
    const bool motion_active = (data->time - init_time_) >= start_delay_;

    if (publisher_ != nullptr && publisher_->trylock()) {
        auto& message                     = publisher_->msg_;
        message.header.stamp              = rclcpp::Time(static_cast<int64_t>(std::llround(data->time * 1e9)));
        message.header.frame_id           = "world";

        const double yaw                  = yaw0_ + motion.yaw;
        message.pose.position.x           = x0_ + motion.x;
        message.pose.position.y           = y0_ + motion.y;
        message.pose.position.z           = z0_;
        message.pose.orientation.w        = std::cos(0.5 * yaw);
        message.pose.orientation.x        = 0.0;
        message.pose.orientation.y        = 0.0;
        message.pose.orientation.z        = std::sin(0.5 * yaw);

        message.twist.linear.x            = motion.vx;
        message.twist.linear.y            = motion.vy;
        message.twist.linear.z            = 0.0;
        message.twist.angular.x           = 0.0;
        message.twist.angular.y           = 0.0;
        message.twist.angular.z           = motion.yaw_rate;

        message.accel.linear.x            = motion.ax;
        message.accel.linear.y            = motion.ay;
        message.accel.linear.z            = 0.0;
        message.accel.angular.x           = 0.0;
        message.accel.angular.y           = 0.0;
        message.accel.angular.z           = motion.yaw_accel;

        message.motion_active             = motion_active;
        publisher_->unlockAndPublish();
    }

    if (tip_publisher_ != nullptr && publish_tip_ && tip_site_id_ >= 0 && base_body_id_ >= 0
        && tip_publisher_->trylock()) {
        // 末端 site 相对基座 body 的真值位姿：R_rel = R_base^T R_site,
        // p_rel = R_base^T (p_site - p_base)。
        const double* rb = &data->xmat[9 * base_body_id_];
        const double* pb = &data->xpos[3 * base_body_id_];
        const double* rs = &data->site_xmat[9 * tip_site_id_];
        const double* ps = &data->site_xpos[3 * tip_site_id_];

        const double dx = ps[0] - pb[0];
        const double dy = ps[1] - pb[1];
        const double dz = ps[2] - pb[2];
        // R_base^T * d（MuJoCo 的 3x3 矩阵按行主序存储）。
        const double px = rb[0] * dx + rb[3] * dy + rb[6] * dz;
        const double py = rb[1] * dx + rb[4] * dy + rb[7] * dz;
        const double pz = rb[2] * dx + rb[5] * dy + rb[8] * dz;

        double rel[9];
        for (int row = 0; row < 3; ++row) {
            for (int col = 0; col < 3; ++col) {
                rel[3 * row + col] = rb[0 * 3 + row] * rs[0 * 3 + col] + rb[1 * 3 + row] * rs[1 * 3 + col]
                                     + rb[2 * 3 + row] * rs[2 * 3 + col];
            }
        }
        mjtNum quat[4];
        mju_mat2Quat(quat, rel);

        auto& message              = tip_publisher_->msg_;
        message.header.stamp       = rclcpp::Time(static_cast<int64_t>(std::llround(data->time * 1e9)));
        message.header.frame_id    = base_body_name_;
        message.pose.position.x    = px;
        message.pose.position.y    = py;
        message.pose.position.z    = pz;
        message.pose.orientation.w = quat[0];
        message.pose.orientation.x = quat[1];
        message.pose.orientation.y = quat[2];
        message.pose.orientation.z = quat[3];
        tip_publisher_->unlockAndPublish();
    }

    if (elastic_publisher_ != nullptr && elastic_publisher_->trylock()) {
        auto& message           = elastic_publisher_->msg_;
        message.header.stamp    = rclcpp::Time(static_cast<int64_t>(std::llround(data->time * 1e9)));
        message.header.frame_id = base_body_name_;
        for (std::size_t i = 0; i < elastic_joint_names_.size(); ++i) {
            message.position[i] = data->qpos[elastic_qpos_adr_[i]];
            message.velocity[i] = data->qvel[elastic_qvel_adr_[i]];
        }
        elastic_publisher_->unlockAndPublish();
    }
}

void BaseMotionPlugin::cleanup() {
    publisher_.reset();
    tip_publisher_.reset();
    elastic_publisher_.reset();
}

}  // namespace arm_base_motion

PLUGINLIB_EXPORT_CLASS(arm_base_motion::BaseMotionPlugin, mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
