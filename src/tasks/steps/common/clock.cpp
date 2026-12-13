#include "steps/common/clock.hpp"

#include <chrono>
#include <utility>

RosTaskClock::RosTaskClock(rclcpp::Node::SharedPtr node)
    : node_(std::move(node)) {}

bool RosTaskClock::ros_ok() const {
    return rclcpp::ok();
}

double RosTaskClock::monotonic_seconds() const {
    return std::chrono::duration<double>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

void RosTaskClock::sleep_with_spin(double seconds) {
    rclcpp::WallRate rate(50.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (node_) {
            rclcpp::spin_some(node_);
        }
        rate.sleep();
    }
}