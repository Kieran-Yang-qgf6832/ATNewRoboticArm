/**
 * @file joint_state_provider.hpp
 * @brief /joint_states 订阅适配器
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include "context/step_interfaces.hpp"

class JointStateProvider : public IJointStateProvider {
public:
    JointStateProvider(rclcpp::Node::SharedPtr node, std::vector<std::string> joints);

    bool wait_for_joint_states(double timeout_sec) override;

    bool have_joint_states() const override { return have_joint_states_; }

    const std::vector<double>& joint_positions() const override { return joint_positions_; }

private:
    void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg);

    rclcpp::Node::SharedPtr node_;
    std::vector<std::string> joints_;
    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr subscription_;
    std::vector<double> joint_positions_;
    bool have_joint_states_{false};
    std::vector<std::string> last_joint_names_;
    bool joint_mismatch_reported_{false};
};