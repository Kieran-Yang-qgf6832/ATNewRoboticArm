/**
 * @file tool_command_publisher.hpp
 * @brief /tool_cmd 开关量发布适配器
 */

#pragma once

#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "context/step_interfaces.hpp"

class ToolCommandPublisher : public IToolSink {
public:
    ToolCommandPublisher(rclcpp::Node::SharedPtr node, const std::string& topic);

    bool publish_tool(bool on) override;

private:
    rclcpp::Publisher<std_msgs::msg::Bool>::SharedPtr publisher_;
};