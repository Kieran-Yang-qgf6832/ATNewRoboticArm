#include "adapters/controller/frame_provider.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <thread>
#include <utility>

#include <tf2/exceptions.h>
#include <tf2/time.hpp>

namespace {

constexpr double kMinSinHalfAngle = 1e-9;
constexpr double kTfLookupTimeoutSeconds = 0.5;
constexpr int kTfWarnThrottleMs = 1000;

void quaternion_to_rotation_vector(double x, double y, double z, double w, std::vector<double>* rotation_vector) {
    if (rotation_vector == nullptr || rotation_vector->size() != 3) {
        return;
    }

    if (w < 0.0) {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }
    w = std::clamp(w, -1.0, 1.0);

    const double half_angle = std::acos(w);
    const double sin_half   = std::sin(half_angle);
    if (std::abs(sin_half) < kMinSinHalfAngle) {
        rotation_vector->assign(3, 0.0);
        return;
    }

    const double scale = 2.0 * half_angle / sin_half;
    (*rotation_vector)[0] = scale * x;
    (*rotation_vector)[1] = scale * y;
    (*rotation_vector)[2] = scale * z;
}

} // namespace

FrameProvider::FrameProvider(rclcpp::Node::SharedPtr node, std::string base_frame, std::string ee_frame,
                             std::string controller_node)
    : node_(std::move(node))
    , base_frame_(std::move(base_frame))
    , ee_frame_(std::move(ee_frame)) {
    if (node_) {
        tf_buffer_   = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
        tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
        cart_traj_status_sub_ = node_->create_subscription<robot_msgs::msg::CartTrajStatus>(
            "/" + controller_node + "/cart_traj_status", rclcpp::QoS(10),
            [this](const robot_msgs::msg::CartTrajStatus::SharedPtr msg) { on_cart_traj_status(msg); });
    }
}

bool FrameProvider::end_effector_pose(std::vector<double>* pose) const {
    return lookup_frame_pose(ee_frame_, pose, nullptr, nullptr);
}

bool FrameProvider::end_effector_quaternion(std::vector<double>* quaternion) const {
    return lookup_frame_pose(ee_frame_, nullptr, quaternion, nullptr);
}

bool FrameProvider::end_effector_pose_in(const std::string& parent, std::vector<double>* pose) const {
    return lookup_frame_pose_in(parent, ee_frame_, pose, nullptr, nullptr);
}

bool FrameProvider::lookup_frame_pose(const std::string& frame, std::vector<double>* pose,
                                      std::vector<double>* quaternion, rclcpp::Time* stamp) const {
    return lookup_frame_pose_in(base_frame_, frame, pose, quaternion, stamp);
}

bool FrameProvider::lookup_frame_pose_in(const std::string& parent, const std::string& frame,
                                         std::vector<double>* pose, std::vector<double>* quaternion,
                                         rclcpp::Time* stamp) const {
    if (pose == nullptr && quaternion == nullptr && stamp == nullptr) {
        return false;
    }
    if (!tf_buffer_ || !node_) {
        return false;
    }

    // 本节点的 TF listener 没有专用线程（spin_thread=false），不能给 canTransform 传非零 timeout；
    // 这里用零超时非阻塞探测 + 自旋泵回调实现等价的 0.5 s 等待。
    const auto tf_deadline =
        std::chrono::steady_clock::now() + std::chrono::duration<double>(kTfLookupTimeoutSeconds);
    while (!tf_buffer_->canTransform(parent, frame, tf2::TimePointZero)) {
        if (std::chrono::steady_clock::now() >= tf_deadline) {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), kTfWarnThrottleMs,
                "TF %s -> %s unavailable within %.3fs", parent.c_str(), frame.c_str(), kTfLookupTimeoutSeconds);
            return false;
        }
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    try {
        const auto transform = tf_buffer_->lookupTransform(parent, frame, tf2::TimePointZero);

        if (pose != nullptr) {
            pose->assign(6, 0.0);
            (*pose)[0] = transform.transform.translation.x;
            (*pose)[1] = transform.transform.translation.y;
            (*pose)[2] = transform.transform.translation.z;

            std::vector<double> rotation_vector(3, 0.0);
            quaternion_to_rotation_vector(
                transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z,
                transform.transform.rotation.w, &rotation_vector);
            (*pose)[3] = rotation_vector[0];
            (*pose)[4] = rotation_vector[1];
            (*pose)[5] = rotation_vector[2];
        }

        if (quaternion != nullptr) {
            quaternion->assign(
                {transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z,
                 transform.transform.rotation.w});
        }

        if (stamp != nullptr) {
            *stamp = rclcpp::Time(transform.header.stamp, node_->get_clock()->get_clock_type());
        }
        return true;
    } catch (const tf2::TransformException& error) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000, "TF %s -> %s lookup failed: %s", parent.c_str(),
            frame.c_str(), error.what());
        return false;
    }
}

bool FrameProvider::cart_traj_comp_active() const {
    if (!have_cart_anchor_ && !cart_comp_active_) {
        return false;
    }
    const auto age = std::chrono::steady_clock::now() - cart_status_time_;
    if (age > std::chrono::milliseconds(1000)) {
        return false;
    }
    return cart_comp_active_;
}

bool FrameProvider::cart_traj_anchor(std::vector<double>* position, std::vector<double>* quaternion) const {
    if (!have_cart_anchor_ || position == nullptr || quaternion == nullptr) {
        return false;
    }
    *position   = cart_anchor_position_;
    *quaternion = cart_anchor_quaternion_;
    return true;
}

void FrameProvider::on_cart_traj_status(const robot_msgs::msg::CartTrajStatus::SharedPtr msg) {
    if (msg == nullptr) {
        return;
    }
    cart_comp_active_      = msg->comp_active;
    cart_status_time_      = std::chrono::steady_clock::now();
    cart_anchor_position_  = {msg->anchor_pose.position.x, msg->anchor_pose.position.y, msg->anchor_pose.position.z};
    cart_anchor_quaternion_ = {msg->anchor_pose.orientation.x, msg->anchor_pose.orientation.y,
                               msg->anchor_pose.orientation.z, msg->anchor_pose.orientation.w};
    have_cart_anchor_      = msg->comp_active;
}