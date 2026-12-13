/**
 * @file pregrasp_planner.hpp
 * @brief box_pregrasp 的几何点生成与球面搜索
 *
 * 首选点 = box_move 的 link6 目标沿箱外法线退 distance；
 * 首选不可解时，以首选点为球心，先试「当前位置方向」，再试箱外半球均匀方向，
 * 每个方向按 search_step 由近到远搜索，命中即停。
 */

#pragma once

#include <string>
#include <vector>

#include <rclcpp/logger.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "modules/box_target.hpp"
#include "steps/common/clock.hpp"
#include "task_manager/task_config.hpp"
#include "adapters/controller/ik_client.hpp"

struct PregraspResult {
    bool success{false};
    std::vector<double> joints;
    std::vector<double> position;    ///< 选中的 link6 目标位置
    std::string direction;           ///< preferred / current / dir_<deg>
    double offset_distance{0.0};     ///< 相对首选点的搜索位移（米）
    int attempts{0};
    std::string message;
};

class PregraspPlanner {
public:
    PregraspPlanner(IIkClient& ik, ITaskClock& clock, rclcpp::Logger logger);

    PregraspResult plan(const BoxGoal& box_goal, const std::vector<double>& current_joints,
                        const std::vector<double>& current_position, const std::vector<double>& current_quaternion,
                        bool constrain_tool_axis, const PregraspConfig& config);

private:
    IIkClient& ik_;
    ITaskClock& clock_;
    rclcpp::Logger logger_;
};