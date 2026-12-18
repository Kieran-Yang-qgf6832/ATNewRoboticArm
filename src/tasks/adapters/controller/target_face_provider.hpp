/**
 * @file target_face_provider.hpp
 * @brief 视觉目标面消息订阅适配器
 */

#pragma once

#include <map>
#include <memory>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <robot_msgs/msg/target_face.hpp>

#include "context/step_interfaces.hpp"

class TargetFaceProvider : public ITargetFaceProvider {
public:
    TargetFaceProvider(rclcpp::Node::SharedPtr node, std::string target_face_topic,
                       std::string big_target_face_topic, std::string big_top_target_face_topic,
                       std::string sky_target_face_topic, std::string ground_target_face_topic,
                       std::string stack_target_face_topic);

    bool latest_target_face(const std::string& frame, robot_msgs::msg::TargetFace* msg) const override;

private:
    void on_target_face(const robot_msgs::msg::TargetFace::SharedPtr msg);

    rclcpp::Node::SharedPtr node_;
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr target_face_sub_;
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr big_target_face_sub_;
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr big_top_target_face_sub_;
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr sky_target_face_sub_;
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr ground_target_face_sub_;
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr stack_target_face_sub_;
    std::map<std::string, robot_msgs::msg::TargetFace> latest_target_faces_;
};