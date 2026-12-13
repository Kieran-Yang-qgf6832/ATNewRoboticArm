/**
 * @file frame_provider.hpp
 * @brief TF 查询适配器：末端位姿、任意帧位姿与 world 补偿锚点
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <robot_msgs/msg/cart_traj_status.hpp>

#include "context/step_interfaces.hpp"

class FrameProvider : public IFrameProvider {
public:
    FrameProvider(rclcpp::Node::SharedPtr node, std::string base_frame, std::string ee_frame,
                  std::string controller_node);

    bool end_effector_pose(std::vector<double>* pose) const override;

    bool end_effector_quaternion(std::vector<double>* quaternion) const override;

    bool end_effector_pose_in(const std::string& parent, std::vector<double>* pose) const override;

    bool lookup_frame_pose(const std::string& frame, std::vector<double>* pose, std::vector<double>* quaternion,
                           rclcpp::Time* stamp) const override;

    bool lookup_frame_pose_in(const std::string& parent, const std::string& frame, std::vector<double>* pose,
                              std::vector<double>* quaternion, rclcpp::Time* stamp) const override;

    bool cart_traj_comp_active() const override;

    bool cart_traj_anchor(std::vector<double>* position, std::vector<double>* quaternion) const override;

private:
    void on_cart_traj_status(const robot_msgs::msg::CartTrajStatus::SharedPtr msg);

    rclcpp::Node::SharedPtr node_;
    std::string base_frame_;
    std::string ee_frame_;
    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
    rclcpp::Subscription<robot_msgs::msg::CartTrajStatus>::SharedPtr cart_traj_status_sub_;
    bool cart_comp_active_{false};
    bool have_cart_anchor_{false};
    std::vector<double> cart_anchor_position_{3, 0.0};
    std::vector<double> cart_anchor_quaternion_{4, 0.0};
    std::chrono::steady_clock::time_point cart_status_time_{};
};