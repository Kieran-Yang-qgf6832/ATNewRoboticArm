/**
 * @file base_motion_provider.hpp
 * @brief 基座运动状态的单一供给源（订阅 + 最近一帧缓存）
 *
 * 背景：`inertial_hold` 与 `base_ff_hold` 原本各自复制了一套订阅、互斥量与外推判断；
 * `cart_traj` 的位姿补偿如果再复制一份，就变成三份实现，而且三个状态在同一拍里可能
 * 看到不同时刻的样本。这里把「订阅 + 最近一帧缓存」收敛到工厂持有的单一实例，
 * 各状态只声明自己的外推上限与超时阈值。
 *
 * 职责边界：
 * - 只负责「拿到最新的基座样本」，**不做**超时判定与失效处置——那属于各状态的
 *   安全策略（hold 态冻结指令、运动态冻结轨迹时间轴，两者语义不同）；
 * - 回调里只做定长拷贝；实时线程用 try_lock 读取，拿不到锁时由调用方沿用上一次
 *   成功读到的样本（各状态自己缓存 `last_base_`）。
 */

#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/qos.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <robot_msgs/msg/base_motion_state.hpp>

#include "base_motion_types.hpp"

namespace arm_controller {

/**
 * @class BaseMotionProvider
 * @brief 工厂层共享的基座状态订阅与缓存
 */
class BaseMotionProvider {
public:
    /**
     * @param node 生命周期节点（用于创建订阅）
     * @param topic 基座话题名；空串表示不订阅（等价于「永远没有样本」）
     */
    BaseMotionProvider(rclcpp_lifecycle::LifecycleNode::SharedPtr node, const std::string& topic)
        : topic_(topic) {
        if (node == nullptr || topic_.empty()) {
            return;
        }
        sub_ = node->create_subscription<robot_msgs::msg::BaseMotionState>(
            topic_, rclcpp::QoS(rclcpp::KeepLast(5)),
            [this](const robot_msgs::msg::BaseMotionState& msg) { on_message(msg); });
    }

    /// 是否收到过至少一帧
    bool ready() const {
        return ready_.load(std::memory_order_relaxed);
    }

    /**
     * @brief 拷出最近一帧（try_lock）
     * @return 拿到锁且已有样本时 true；实时线程拿不到锁时应沿用自己缓存的上一帧
     */
    bool copy_latest(BaseMotionSample* out) const {
        if (out == nullptr) {
            return false;
        }
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock() || !ready_.load(std::memory_order_relaxed)) {
            return false;
        }
        *out = latest_;
        return true;
    }

    const std::string& topic() const { return topic_; }

    /// 累计被丢弃的非法帧数（非有限值 / 零四元数）
    uint32_t dropped_count() const { return dropped_.load(std::memory_order_relaxed); }

private:
    void on_message(const robot_msgs::msg::BaseMotionState& msg) {
        BaseMotionSample sample;
        sample.stamp_ns = rclcpp::Time(msg.header.stamp).nanoseconds();
        sample.position = Eigen::Vector3d(msg.pose.position.x, msg.pose.position.y, msg.pose.position.z);
        sample.orientation =
            Eigen::Quaterniond(msg.pose.orientation.w, msg.pose.orientation.x, msg.pose.orientation.y, msg.pose.orientation.z);
        sample.linear_velocity = Eigen::Vector3d(msg.twist.linear.x, msg.twist.linear.y, msg.twist.linear.z);
        sample.angular_velocity = Eigen::Vector3d(msg.twist.angular.x, msg.twist.angular.y, msg.twist.angular.z);
        sample.linear_acceleration = Eigen::Vector3d(msg.accel.linear.x, msg.accel.linear.y, msg.accel.linear.z);
        sample.angular_acceleration = Eigen::Vector3d(msg.accel.angular.x, msg.accel.angular.y, msg.accel.angular.z);
        sample.motion_active        = msg.motion_active;

        // 非法帧直接丢弃：零四元数或非有限值一旦进入外推会污染整段参考，
        // 而丢弃只会让样本自然老化，各状态的超时分支能正确处理。
        if (!sample.position.allFinite() || !sample.orientation.coeffs().allFinite() || !sample.linear_velocity.allFinite()
            || !sample.angular_velocity.allFinite() || !sample.linear_acceleration.allFinite()
            || !sample.angular_acceleration.allFinite() || sample.orientation.norm() < 1e-9) {
            dropped_.fetch_add(1, std::memory_order_relaxed);
            return;
        }

        std::lock_guard<std::mutex> lock(mutex_);
        latest_ = sample;
        ready_.store(true, std::memory_order_relaxed);
    }

    mutable std::mutex mutex_;
    BaseMotionSample latest_;
    std::atomic<bool> ready_{false};
    std::atomic<uint32_t> dropped_{0};
    std::string topic_;
    rclcpp::Subscription<robot_msgs::msg::BaseMotionState>::SharedPtr sub_;
};

}  // namespace arm_controller
