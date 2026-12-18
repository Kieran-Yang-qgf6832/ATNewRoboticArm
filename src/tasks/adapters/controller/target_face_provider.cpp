#include "adapters/controller/target_face_provider.hpp"

#include <utility>

TargetFaceProvider::TargetFaceProvider(rclcpp::Node::SharedPtr node, std::string target_face_topic,
                                       std::string big_target_face_topic,
                                       std::string big_top_target_face_topic,
                                       std::string sky_target_face_topic,
                                       std::string ground_target_face_topic,
                                       std::string stack_target_face_topic)
    : node_(std::move(node)) {
    if (node_) {
        target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
            target_face_topic, rclcpp::QoS(10),
            [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
        big_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
            big_target_face_topic, rclcpp::QoS(10),
            [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
        big_top_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
            big_top_target_face_topic, rclcpp::QoS(10),
            [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
        sky_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
            sky_target_face_topic, rclcpp::QoS(10),
            [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
        ground_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
            ground_target_face_topic, rclcpp::QoS(10),
            [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
        stack_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
            stack_target_face_topic, rclcpp::QoS(10),
            [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
    }
}

bool TargetFaceProvider::latest_target_face(const std::string& frame, robot_msgs::msg::TargetFace* msg) const {
    if (msg == nullptr || frame.empty()) {
        return false;
    }
    const auto it = latest_target_faces_.find(frame);
    if (it == latest_target_faces_.end()) {
        return false;
    }
    *msg = it->second;
    return true;
}

void TargetFaceProvider::on_target_face(const robot_msgs::msg::TargetFace::SharedPtr msg) {
    if (msg == nullptr || msg->child_frame_id.empty()) {
        return;
    }
    latest_target_faces_[msg->child_frame_id] = *msg;
}