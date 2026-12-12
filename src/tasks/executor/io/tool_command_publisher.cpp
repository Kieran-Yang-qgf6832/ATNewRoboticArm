#include "io/tool_command_publisher.hpp"

ToolCommandPublisher::ToolCommandPublisher(rclcpp::Node& node, const std::string& topic) {
    publisher_ = node.create_publisher<std_msgs::msg::Bool>(topic, rclcpp::QoS(10).transient_local());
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