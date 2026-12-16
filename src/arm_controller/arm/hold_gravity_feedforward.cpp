#include "hold_gravity_feedforward.hpp"
#include "arm_fsm_state_preamble.hpp"

void HoldGravityFeedforward::initialize(FSMArmControlFactory* factory, std::size_t joint_count, const char* state_name) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    // 只在构造阶段读参数与分配内存，run() 里不再碰参数（实时约束）。
    bool gravity_compensation_param       = true;
    const bool gravity_compensation_found = factory->node_->get_parameter("gravity_compensation", gravity_compensation_param);
    enabled_                              = gravity_compensation_param;

    double gravity_scale_param = 1.0;
    factory->node_->get_parameter("gravity_compensation_scale", gravity_scale_param);
    // 参数回调已经拒绝越界值；这里再夹一次，防止直接改 YAML 绕过校验。
    scale_ = std::clamp(gravity_scale_param, 0.0, 1.0);

    RCLCPP_INFO(
        factory->node_->get_logger(), "%s: gravity_compensation=%s scale=%.3f (param found=%s)", state_name != nullptr ? state_name : "?",
        enabled_ ? "true" : "false", scale_, gravity_compensation_found ? "yes" : "no");

    const auto dof = static_cast<Eigen::Index>(joint_count);
    joint_pos_.resize(dof);
    zero_.setZero(dof);
    torque_.resize(dof);
    payload_torque_.setZero(dof);
    available_ = false;
}

bool HoldGravityFeedforward::refresh(FSMArmControlFactory* factory, std::size_t joint_count, const char* state_name) {
    if (!enabled_ || factory == nullptr) {
        available_ = false;
        return false;
    }
    available_ = compute_gravity_torque(factory, joint_count, &joint_pos_, zero_, &torque_, state_name);
    payload_torque_.setZero();
    payload_scale_ = 1.0;
    if (available_ && factory->payload_state_ != nullptr) {
        PayloadParams payload;
        double payload_scale = 1.0;
        if (factory->payload_state_->snapshot(&payload, &payload_scale) && payload.valid) {
            if (factory->payload_torque_buffer_.size() == static_cast<Eigen::Index>(joint_count)
                && factory->model_->payload_torque(
                    joint_pos_, zero_, zero_, payload, &factory->payload_torque_buffer_)) {
                payload_torque_ = factory->payload_torque_buffer_;
                payload_scale_  = payload_scale;
            }
        }
    }
    return available_;
}

float HoldGravityFeedforward::torque(std::size_t index) const {
    if (!available_ || index >= static_cast<std::size_t>(torque_.size())) {
        return 0.0f;
    }
    const double value = torque_(static_cast<Eigen::Index>(index)) * scale_
                         + (index < static_cast<std::size_t>(payload_torque_.size())
                                ? payload_torque_(static_cast<Eigen::Index>(index)) * payload_scale_
                                : 0.0);
    return static_cast<float>(value);
}
