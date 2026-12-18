/**
 * @file box_target.hpp
 * @brief box 目标面的获取、快照共享与 link6 目标解析
 *
 * box_pregrasp 与 box_move 共用同一帧目标：前者写入 BoxTargetStore，后者在
 * max_age 内复用；过期重读时比较位置漂移，避免 pregrasp 与最终目标不一致。
 */

#pragma once

#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include <rclcpp/clock.hpp>
#include <rclcpp/logger.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "steps/common/clock.hpp"
#include "context/step_interfaces.hpp"

/// 一帧有效的 target_face 快照
struct BoxTargetSnapshot {
    bool valid{false};
    std::string frame;
    std::vector<double> face_position;   ///< [x, y, z, rx, ry, rz]（base 系）
    std::vector<double> face_quaternion; ///< [x, y, z, w]（base 系）
    rclcpp::Time stamp{0, 0, RCL_ROS_TIME};
    double age{0.0};                     ///< 获取时的目标消息年龄（秒，仅日志/诊断）
    int layer_key{-1};                   ///< 堆塔层号：0=绿心，1=底层顶，2=中层顶
    std::vector<std::string> issues;     ///< 目标消息携带的 issues（如 stack-full）
};

/// box_pregrasp → box_move 的目标快照共享
class BoxTargetStore {
public:
    void store(const BoxTargetSnapshot& snapshot);

    /// 清空快照（每次 Task 开始时调用，避免跨任务残留）
    void clear();

    /// 读取最近一次快照（不检查年龄）
    bool peek(BoxTargetSnapshot* snapshot) const;

    /// 读取仍未过期的快照；同时刷新 age
    bool load_fresh(double max_age, const rclcpp::Clock::SharedPtr& clock, BoxTargetSnapshot* snapshot) const;

    /// 两帧快照的面心位置差（米）
    static double position_distance(const BoxTargetSnapshot& a, const BoxTargetSnapshot& b);

private:
    mutable std::mutex mutex_;
    BoxTargetSnapshot snapshot_;
};

/// 目标面获取配置（由 box_move 全局段提供）；帧名由每个步骤显式给出
struct BoxTargetConfig {
    double max_age{0.5};
    double target_timeout{5.0};
    bool require_fresh_stamp{true}; ///< 要求目标 stamp 不早于本次 acquire 开始
};

/// 由目标面解析出的 box_move link6 目标
struct BoxGoal {
    std::vector<double> position;      ///< [x, y, z]
    std::vector<double> orientation;   ///< [x, y, z, w]；不约束工具轴时为空
    std::vector<double> face_position; ///< 面心 6 维位姿
    std::vector<double> face_quaternion;
    std::vector<double> normal;        ///< 箱外法线（base 系单位向量）
    double age{0.0};
};

/**
 * @brief 等待并解析 target_face
 */
class BoxTargetResolver {
public:
    BoxTargetResolver(ITargetFaceProvider& targets, IFrameProvider& frames, ITaskClock& clock,
                      rclcpp::Clock::SharedPtr ros_clock, rclcpp::Logger logger, BoxTargetConfig config);

    /// 等待指定帧的一帧 valid 且时间戳新鲜的目标面
    /// @param terminal_issues 可选输出：检测器返回的终止性 issues（stack-full / stack-overflow）
    bool acquire(const std::string& frame, BoxTargetSnapshot* snapshot, std::string* error,
                 std::vector<std::string>* terminal_issues = nullptr);

    /**
     * @brief 由快照计算 link6 目标（含 tool_offset 与 offset）
     * @param constrain_tool_axis 是否构造目标工具轴姿态
     */
    bool resolve_goal(const BoxTargetSnapshot& snapshot, double tool_offset, const std::vector<double>& offset,
                      bool constrain_tool_axis, robot_msgs::tool_axis::ToolAxis tool_axis, BoxGoal* goal,
                      std::string* error) const;

    /**
     * @brief 由快照计算 link6 目标，可选自定义工具姿态
     *
     * orientation_override 为空时与上一重载完全一致。非空时按该四元数确定工具轴：
     * tool_offset 沿工具轴方向扣除（而不是沿目标面法线），offset 仍为工具尖端相对
     * 面心的基座系偏移。用于 box_move 的侧立放置等非竖直工具姿态。
     */
    bool resolve_goal(const BoxTargetSnapshot& snapshot, double tool_offset, const std::vector<double>& offset,
                      const std::vector<double>& orientation_override, bool constrain_tool_axis,
                      robot_msgs::tool_axis::ToolAxis tool_axis, BoxGoal* goal, std::string* error) const;

private:
    ITargetFaceProvider& targets_;
    IFrameProvider& frames_;
    ITaskClock& clock_;
    rclcpp::Clock::SharedPtr ros_clock_;
    rclcpp::Logger logger_;
    BoxTargetConfig config_;
};