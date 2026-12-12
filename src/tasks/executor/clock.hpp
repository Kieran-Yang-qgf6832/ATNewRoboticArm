/**
 * @file clock.hpp
 * @brief 任务层等待时钟接口
 *
 * handler 通过本接口等待（同时驱动 ROS 回调），单测用 FakeClock 替代真实时间。
 */

#pragma once

#include <memory>

#include <rclcpp/rclcpp.hpp>

class ITaskClock {
public:
    virtual ~ITaskClock() = default;

    /// @return ROS 是否仍在运行
    virtual bool ros_ok() const = 0;

    /// @return 单调时钟秒数
    virtual double monotonic_seconds() const = 0;

    /**
     * @brief 边自旋边等待
     * @param seconds 等待时长（秒）
     */
    virtual void sleep_with_spin(double seconds) = 0;
};

/// 基于 runner 节点的真实时钟：等待期间持续处理订阅与 TF 回调。
class RosTaskClock : public ITaskClock {
public:
    explicit RosTaskClock(rclcpp::Node::SharedPtr node);

    bool ros_ok() const override;

    double monotonic_seconds() const override;

    void sleep_with_spin(double seconds) override;

private:
    rclcpp::Node::SharedPtr node_;
};