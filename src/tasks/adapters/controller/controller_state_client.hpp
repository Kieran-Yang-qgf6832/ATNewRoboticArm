/**
 * @file controller_state_client.hpp
 * @brief arm_controller 参数服务适配器：exp_state / current_state
 */

#pragma once

#include <memory>
#include <string>

#include <rcl_interfaces/srv/get_parameters.hpp>
#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>

#include "context/step_interfaces.hpp"

class ControllerStateClient : public IControllerStateClient {
public:
    ControllerStateClient(rclcpp::Node::SharedPtr node, std::string controller_node, double idle_timeout = 0.5);

    /// 等待控制器参数服务可用
    bool wait_for_service(double timeout_sec) const;

    bool set_exp_state(const std::string& state_name, double timeout_sec = 5.0) override;

    std::string controller_state(double timeout_sec = 2.0) const override;

    bool require_controller_idel(const std::string& task_name, double timeout_sec = -1.0) const override;

    void spin_some() override;

    const std::string& controller_node() const { return controller_node_; }

private:
    rclcpp::Node::SharedPtr node_;
    std::string controller_node_;
    double idle_timeout_{0.5};
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_param_cli_;
    rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr get_param_cli_;
};