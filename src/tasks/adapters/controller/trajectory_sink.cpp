#include "adapters/controller/trajectory_sink.hpp"

#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>
#include <utility>

#include <robot_msgs/msg/vector.hpp>

namespace {

constexpr std::size_t kTaskDof = 6;
constexpr std::size_t kCartWaypointDof = 7;

template <typename MessageT>
bool fill_trajectory_message(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds,
                             std::size_t dof, MessageT* msg) {
    if (msg == nullptr || points.empty() || points.size() != seconds.size()) {
        return false;
    }

    msg->seconds = seconds;
    msg->position.reserve(points.size());
    for (const auto& point : points) {
        if (point.size() != dof) {
            return false;
        }
        robot_msgs::msg::Vector vector;
        vector.pos = point;
        msg->position.push_back(std::move(vector));
    }
    return true;
}

bool fill_waypoint_message(std::uint8_t space, const std::vector<std::vector<double>>& waypoints, std::size_t dof,
                           double total_duration, robot_msgs::msg::WaypointTrajCmd* msg) {
    if (msg == nullptr || waypoints.empty()) {
        return false;
    }

    msg->space          = space;
    msg->total_duration = static_cast<float>(total_duration > 0.0 ? total_duration : 0.0);
    msg->waypoints.reserve(waypoints.size());
    for (const auto& point : waypoints) {
        if (point.size() != dof) {
            return false;
        }
        robot_msgs::msg::Vector vector;
        vector.pos.reserve(point.size());
        for (const double value : point) {
            if (!std::isfinite(value)) {
                return false;
            }
            vector.pos.push_back(static_cast<float>(value));
        }
        msg->waypoints.push_back(std::move(vector));
    }
    return true;
}

} // namespace

TrajectorySink::TrajectorySink(rclcpp::Node::SharedPtr node, std::string cart_traj_topic,
                               std::string joint_traj_topic, std::string admittance_topic, std::size_t joint_count)
    : node_(std::move(node))
    , joint_count_(joint_count) {
    if (node_) {
        cart_traj_pub_  = node_->create_publisher<robot_msgs::msg::CartTrajCmd>(cart_traj_topic, 10);
        joint_traj_pub_ = node_->create_publisher<robot_msgs::msg::JointTrajCmd>(joint_traj_topic, 10);
        admittance_pub_ = node_->create_publisher<robot_msgs::msg::AdmittanceCmd>(admittance_topic, 10);
        joint_waypoints_pub_ =
            node_->create_publisher<robot_msgs::msg::WaypointTrajCmd>("arm_joint_waypoints", 10);
        cart_waypoints_pub_ =
            node_->create_publisher<robot_msgs::msg::WaypointTrajCmd>("arm_cart_waypoints", 10);
        waypoint_duration_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
            "arm_waypoints_duration", rclcpp::QoS(10),
            [this](const std_msgs::msg::Float64::SharedPtr msg) { on_waypoint_duration(msg); });
    }
}

bool TrajectorySink::publish_cart_traj(const std::vector<std::vector<float>>& points,
                                       const std::vector<float>& seconds, std::uint8_t mode,
                                       double position_pass_tolerance) const {
    robot_msgs::msg::CartTrajCmd msg;
    if (!fill_trajectory_message(points, seconds, kTaskDof, &msg)) {
        return false;
    }

    msg.mode                    = mode;
    msg.position_pass_tolerance = position_pass_tolerance > 0.0 ? static_cast<float>(position_pass_tolerance) : 0.0f;
    cart_traj_pub_->publish(msg);
    return true;
}

bool TrajectorySink::publish_joint_traj(const std::vector<std::vector<float>>& points,
                                        const std::vector<float>& seconds) const {
    robot_msgs::msg::JointTrajCmd msg;
    if (!fill_trajectory_message(points, seconds, joint_count_, &msg)) {
        return false;
    }

    joint_traj_pub_->publish(msg);
    return true;
}

bool TrajectorySink::publish_admittance(const std::vector<std::vector<float>>& points,
                                        const std::vector<float>& seconds) const {
    robot_msgs::msg::AdmittanceCmd msg;
    if (!fill_trajectory_message(points, seconds, kTaskDof, &msg)) {
        return false;
    }

    admittance_pub_->publish(msg);
    return true;
}

bool TrajectorySink::publish_joint_waypoints(const std::vector<std::vector<double>>& waypoints,
                                             double total_duration) const {
    if (joint_waypoints_pub_ == nullptr) {
        return false;
    }

    robot_msgs::msg::WaypointTrajCmd msg;
    if (!fill_waypoint_message(
            robot_msgs::msg::WaypointTrajCmd::SPACE_JOINT, waypoints, joint_count_, total_duration, &msg)) {
        return false;
    }

    joint_waypoints_pub_->publish(msg);
    return true;
}

bool TrajectorySink::publish_cart_waypoints(const std::vector<std::vector<double>>& waypoints,
                                            double total_duration) const {
    if (cart_waypoints_pub_ == nullptr) {
        return false;
    }

    robot_msgs::msg::WaypointTrajCmd msg;
    if (!fill_waypoint_message(
            robot_msgs::msg::WaypointTrajCmd::SPACE_CARTESIAN, waypoints, kCartWaypointDof, total_duration, &msg)) {
        return false;
    }

    cart_waypoints_pub_->publish(msg);
    return true;
}

void TrajectorySink::clear_waypoint_duration() {
    waypoint_duration_      = 0.0;
    have_waypoint_duration_ = false;
}

bool TrajectorySink::wait_for_waypoint_duration(double timeout_sec, double* duration) {
    rclcpp::WallRate rate(50.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        if (node_) {
            rclcpp::spin_some(node_);
        }
        if (have_waypoint_duration_) {
            if (duration != nullptr) {
                *duration = waypoint_duration_;
            }
            return true;
        }
        rate.sleep();
    }
    return false;
}

void TrajectorySink::on_waypoint_duration(const std_msgs::msg::Float64::SharedPtr msg) {
    if (msg == nullptr) {
        return;
    }
    waypoint_duration_      = msg->data;
    have_waypoint_duration_ = true;
}