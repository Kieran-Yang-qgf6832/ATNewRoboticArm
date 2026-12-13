/**
 * @file trajectory_sink.hpp
 * @brief 轨迹指令发布适配器
 */

#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/float64.hpp>

#include <robot_msgs/msg/admittance_cmd.hpp>
#include <robot_msgs/msg/cart_traj_cmd.hpp>
#include <robot_msgs/msg/joint_traj_cmd.hpp>
#include <robot_msgs/msg/waypoint_traj_cmd.hpp>

#include "context/step_interfaces.hpp"

class TrajectorySink : public ITrajectorySink {
public:
    TrajectorySink(rclcpp::Node::SharedPtr node, std::string cart_traj_topic, std::string joint_traj_topic,
                   std::string admittance_topic, std::size_t joint_count);

    bool publish_cart_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds,
                           std::uint8_t mode = 0, double position_pass_tolerance = 0.0) const override;

    bool publish_joint_traj(const std::vector<std::vector<float>>& points,
                            const std::vector<float>& seconds) const override;

    bool publish_admittance(const std::vector<std::vector<float>>& points,
                            const std::vector<float>& seconds) const override;

    bool publish_joint_waypoints(const std::vector<std::vector<double>>& waypoints,
                                 double total_duration) const override;

    bool publish_cart_waypoints(const std::vector<std::vector<double>>& waypoints,
                                double total_duration) const override;

    void clear_waypoint_duration() override;

    bool wait_for_waypoint_duration(double timeout_sec, double* duration) override;

private:
    void on_waypoint_duration(const std_msgs::msg::Float64::SharedPtr msg);

    rclcpp::Node::SharedPtr node_;
    std::size_t joint_count_{5};
    rclcpp::Publisher<robot_msgs::msg::CartTrajCmd>::SharedPtr cart_traj_pub_;
    rclcpp::Publisher<robot_msgs::msg::JointTrajCmd>::SharedPtr joint_traj_pub_;
    rclcpp::Publisher<robot_msgs::msg::AdmittanceCmd>::SharedPtr admittance_pub_;
    rclcpp::Publisher<robot_msgs::msg::WaypointTrajCmd>::SharedPtr joint_waypoints_pub_;
    rclcpp::Publisher<robot_msgs::msg::WaypointTrajCmd>::SharedPtr cart_waypoints_pub_;
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr waypoint_duration_sub_;
    double waypoint_duration_{0.0};
    bool have_waypoint_duration_{false};
};