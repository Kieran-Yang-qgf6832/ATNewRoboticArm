/**
 * @file detection_mode_client.hpp
 * @brief usb_stereo 检测模式服务客户端
 */

#pragma once

#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <robot_msgs/srv/set_detection_mode.hpp>

#include "context/step_interfaces.hpp"

class DetectionModeClient : public IDetectionModeClient {
public:
    DetectionModeClient(rclcpp::Node::SharedPtr node, std::string service_name,
                        double service_wait_timeout_s, double request_timeout_s);

    bool set_detection_mode(const std::string& mode, std::string* error) override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<robot_msgs::srv::SetDetectionMode>::SharedPtr client_;
    double service_wait_timeout_s_{5.0};
    double request_timeout_s_{1.0};
};