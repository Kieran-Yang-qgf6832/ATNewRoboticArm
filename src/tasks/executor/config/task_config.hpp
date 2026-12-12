/**
 * @file task_config.hpp
 * @brief 任务层配置数据结构
 *
 * 把原先散落在 TaskExecutor 成员里的全局配置集中成值对象：
 * - TaskConfig 对应 tasks.yaml 的跨步骤共享段与序列；
 * - TaskRuntimeConfig 对应 task_runner 的节点参数。
 *
 * 每个步骤的默认参数位于 executor/steps/<step>/<step>.yaml，不放入本结构。
 */

#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include <robot_msgs/tool_axis.hpp>

#include "step_types.hpp"

/// 末端执行器语义名（tools 段）
struct ToolConfig {
    std::string name{"tool"};
    std::string on{"on"};
    std::string off{"off"};
};

/// box_move 的全局默认（box_move 段）
struct BoxMoveConfig {
    std::string frame{"target_face"};
    double tool_offset{0.039};
    double target_timeout{5.0};
    double max_age{0.5};
};

/// joint_console 的关节限位（joint_limits 段）
struct JointLimitConfig {
    double max_step_rad{0.0};
    std::vector<double> min;
    std::vector<double> max;
};

/// box_pregrasp 的搜索与 IK 预算（pregrasp 段）
struct PregraspConfig {
    double distance{0.10};                 ///< 沿箱外法线退出的首选距离（米）
    double search_radius{0.10};            ///< 球面搜索半径（米）
    double search_step{0.01};              ///< 搜索步长（米）
    double snapshot_drift_tolerance{0.01}; ///< box_move 重读目标与快照的允许位置差（米）
    double service_wait_s{5.0};            ///< SolveIK 服务可用等待（秒）
    double request_timeout_s{1.0};         ///< 单次 SolveIK 超时（秒）
    double search_budget_s{15.0};          ///< 全部搜索总预算（秒）
    int direction_count{8};                ///< 当前位置方向之外的球面方向数
};

/**
 * @brief tasks.yaml 的跨步骤共享配置与任务序列
 */
struct TaskConfig {
    ToolConfig tool;
    BoxMoveConfig box_move;
    JointLimitConfig joint_limits;
    PregraspConfig pregrasp;
    std::size_t joint_count{5};      ///< 关节数（由 TaskContext 的 joints 顺序决定）
    double max_drift_deg{10.0};      ///< pos_move 默认姿态漂移告警阈值（度）
    double axis_tolerance_deg{5.0};  ///< pos_move / box_move 工具轴通过容差（度）
    std::map<std::string, std::vector<double>> points;    ///< 命名关节目标点
    std::map<std::string, std::vector<double>> positions; ///< 命名基座系绝对目标
    std::map<std::string, std::vector<Step>> sequences;   ///< 序列名 -> 步骤列表
};

/// task_runner 节点参数
struct TaskRuntimeConfig {
    double step_timeout{30.0};           ///< 单步骤超时（秒）
    double idel_hold{0.3};               ///< 切到 idel 后的稳定时长（秒）
    double settle_duration{0.3};         ///< 切入运动状态后的稳定时长（秒）
    double state_settle{0.6};            ///< 控制器状态刷新后的稳定期（秒）
    double console_default_duration{3.0}; ///< joint_console 缺省执行时间（秒）
    bool box_move_tool_axis{true};       ///< box_move 是否约束工具轴
    robot_msgs::tool_axis::ToolAxis tool_axis{robot_msgs::tool_axis::ToolAxis::PlusZ};
};