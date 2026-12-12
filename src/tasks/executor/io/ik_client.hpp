/**
 * @file ik_client.hpp
 * @brief 任务层 SolveIK 客户端
 */

#pragma once

#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <robot_msgs/srv/solve_ik.hpp>

struct IkRequest {
    uint8_t mode{0};
    std::vector<double> pose;  ///< [x, y, z, rx, ry, rz]
    std::vector<double> seed;  ///< 当前实测关节角
};

struct IkResponse {
    bool success{false};
    uint8_t error_code{0};
    std::vector<double> joints;
    std::string message;
};

class IIkClient {
public:
    virtual ~IIkClient() = default;

    virtual IkResponse solve(const IkRequest& request) = 0;
};

class RosIkClient : public IIkClient {
public:
    RosIkClient(rclcpp::Node::SharedPtr node, std::string service_name, double service_wait_s,
                double request_timeout_s);

    IkResponse solve(const IkRequest& request) override;

private:
    rclcpp::Node::SharedPtr node_;
    rclcpp::Client<robot_msgs::srv::SolveIK>::SharedPtr client_;
    std::string service_name_;
    double service_wait_s_{5.0};
    double request_timeout_s_{1.0};
};