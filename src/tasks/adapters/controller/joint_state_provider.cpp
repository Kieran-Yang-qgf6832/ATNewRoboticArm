#include "adapters/controller/joint_state_provider.hpp"

#include <algorithm>
#include <chrono>
#include <cstddef>
#include <iterator>
#include <string>
#include <thread>
#include <utility>

namespace {

std::string join_names(const std::vector<std::string>& names) {
    std::string text;
    for (const auto& name : names) {
        if (!text.empty()) {
            text += ", ";
        }
        text += name;
    }
    return text;
}

} // namespace

JointStateProvider::JointStateProvider(rclcpp::Node::SharedPtr node, std::vector<std::string> joints)
    : node_(std::move(node))
    , joints_(std::move(joints)) {
    joint_positions_.assign(joints_.size(), 0.0);
    if (node_) {
        subscription_ = node_->create_subscription<sensor_msgs::msg::JointState>(
            "joint_states", rclcpp::SensorDataQoS(),
            [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_state(msg); });
    }
}

bool JointStateProvider::wait_for_joint_states(double timeout_sec) {
    rclcpp::WallRate rate(100.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (node_) {
            rclcpp::spin_some(node_);
        }
        if (have_joint_states_) {
            return true;
        }
        rate.sleep();
    }
    RCLCPP_ERROR(
        node_->get_logger(),
        "no usable /joint_states received; is joint_state_broadcaster running? "
        "(expected joints: [%s]; last received: [%s])",
        join_names(joints_).c_str(), last_joint_names_.empty() ? "<none>" : join_names(last_joint_names_).c_str());
    return false;
}

void JointStateProvider::on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg == nullptr || msg->name.size() != msg->position.size()) {
        return;
    }

    last_joint_names_ = msg->name;

    std::vector<double> positions;
    positions.reserve(joints_.size());
    for (const auto& joint : joints_) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), joint);
        if (it == msg->name.end()) {
            if (!joint_mismatch_reported_) {
                joint_mismatch_reported_ = true;
                RCLCPP_ERROR(
                    node_->get_logger(),
                    "/joint_states is missing joint '%s' (task_runner joints: [%s]; received: [%s]); "
                    "the 'joints' parameter does not match this arm profile "
                    "(6dof: joint1..joint5, 4dof: joint1..joint4)",
                    joint.c_str(), join_names(joints_).c_str(), join_names(msg->name).c_str());
            }
            return;
        }
        const auto index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
        positions.push_back(msg->position[index]);
    }

    joint_positions_   = std::move(positions);
    have_joint_states_ = true;
}