#include "adapters/controller/controller_state_client.hpp"

#include <chrono>
#include <thread>
#include <utility>

#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>

#include <robot_msgs/contracts.hpp>

namespace {

const char kIdleState[] = "idel";

} // namespace

ControllerStateClient::ControllerStateClient(rclcpp::Node::SharedPtr node, std::string controller_node,
                                             double idle_timeout)
    : node_(std::move(node))
    , controller_node_(std::move(controller_node))
    , idle_timeout_(idle_timeout) {
    if (node_) {
        set_param_cli_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
            "/" + controller_node_ + "/set_parameters");
        get_param_cli_ = node_->create_client<rcl_interfaces::srv::GetParameters>(
            "/" + controller_node_ + "/get_parameters");
    }
}

bool ControllerStateClient::wait_for_service(double timeout_sec) const {
    if (!set_param_cli_ || !set_param_cli_->wait_for_service(std::chrono::duration<double>(timeout_sec))) {
        RCLCPP_ERROR(
            node_->get_logger(), "service /%s/set_parameters is unavailable; is the controller loaded and active?",
            controller_node_.c_str());
        return false;
    }
    return true;
}

bool ControllerStateClient::set_exp_state(const std::string& state_name, double timeout_sec) {
    auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    rcl_interfaces::msg::Parameter param;
    param.name               = robot_msgs::contracts::kExpStateParam;
    param.value.type         = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    param.value.string_value = state_name;
    request->parameters.push_back(param);

    auto future = set_param_cli_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future, std::chrono::duration<double>(timeout_sec))
        != rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "failed to set exp_state=%s", state_name.c_str());
        return false;
    }

    const auto response = future.get();
    if (!response->results.empty() && !response->results.front().successful) {
        RCLCPP_ERROR(
            node_->get_logger(), "set exp_state=%s rejected: %s", state_name.c_str(),
            response->results.front().reason.c_str());
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "exp_state -> %s", state_name.c_str());
    return true;
}

std::string ControllerStateClient::controller_state(double timeout_sec) const {
    if (!get_param_cli_ || !get_param_cli_->wait_for_service(std::chrono::duration<double>(timeout_sec))) {
        return {};
    }

    auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    request->names.push_back("current_state");
    auto future = get_param_cli_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future, std::chrono::duration<double>(timeout_sec))
        != rclcpp::FutureReturnCode::SUCCESS) {
        return {};
    }

    const auto response = future.get();
    if (response->values.empty()) {
        return {};
    }
    return response->values.front().string_value;
}

bool ControllerStateClient::require_controller_idel(const std::string& task_name, double timeout_sec) const {
    const double wait_sec = timeout_sec >= 0.0 ? timeout_sec : idle_timeout_;
    const auto deadline   = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_sec);
    std::string state;
    while (rclcpp::ok()) {
        state = controller_state(0.5);
        if (state == kIdleState) {
            return true;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    RCLCPP_ERROR(
        node_->get_logger(),
        "cannot start %s: arm_controller is in state '%s' instead of '%s' (waited %.1f s); "
        "wait for the previous task to finish or switch the controller back to idel",
        task_name.c_str(), state.empty() ? "<unknown>" : state.c_str(), kIdleState, wait_sec);
    return false;
}

void ControllerStateClient::spin_some() {
    if (node_) {
        rclcpp::spin_some(node_);
    }
}