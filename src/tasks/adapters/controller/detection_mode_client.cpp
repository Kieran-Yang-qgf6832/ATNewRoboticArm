#include "adapters/controller/detection_mode_client.hpp"

#include <chrono>
#include <string>
#include <utility>

namespace {

std::string fail(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return message;
}

}  // namespace

DetectionModeClient::DetectionModeClient(rclcpp::Node::SharedPtr node, std::string service_name,
                                         double service_wait_timeout_s, double request_timeout_s)
    : node_(std::move(node))
    , service_wait_timeout_s_(service_wait_timeout_s)
    , request_timeout_s_(request_timeout_s) {
    if (node_) {
        client_ = node_->create_client<robot_msgs::srv::SetDetectionMode>(service_name);
    }
}

bool DetectionModeClient::set_detection_mode(const std::string& mode, std::string* error) {
    if (!node_ || !client_) {
        fail(error, "detection mode service client is unavailable");
        return false;
    }
    if (!client_->wait_for_service(
            std::chrono::duration_cast<std::chrono::nanoseconds>(
                std::chrono::duration<double>(service_wait_timeout_s_)))) {
        fail(error, "timed out waiting for detection mode service '"
                        + std::string(client_->get_service_name()) + "'");
        return false;
    }
    auto request = std::make_shared<robot_msgs::srv::SetDetectionMode::Request>();
    request->mode = mode;
    auto future = client_->async_send_request(request);
    const auto status = rclcpp::spin_until_future_complete(
        node_, future,
        std::chrono::duration_cast<std::chrono::nanoseconds>(
            std::chrono::duration<double>(request_timeout_s_)));
    if (status != rclcpp::FutureReturnCode::SUCCESS) {
        fail(error, "detection mode service call timed out for mode '" + mode + "'");
        return false;
    }
    const auto response = future.get();
    if (!response->success) {
        fail(error, "detector rejected mode '" + mode + "': " + response->message);
        return false;
    }
    return true;
}