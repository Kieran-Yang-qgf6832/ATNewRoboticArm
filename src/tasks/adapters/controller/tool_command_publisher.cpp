#include "adapters/controller/tool_command_publisher.hpp"

#include <utility>

ToolCommandPublisher::ToolCommandPublisher(rclcpp::Node::SharedPtr node, const std::string& topic) {
    if (node) {
        publisher_ = node->create_publisher<std_msgs::msg::Bool>(topic, rclcpp::QoS(10).transient_local());
    }
}

bool ToolCommandPublisher::publish_tool(bool on) {
    if (!publisher_) {
        return false;
    }
    std_msgs::msg::Bool message;
    message.data = on;
    publisher_->publish(message);
    return true;
}