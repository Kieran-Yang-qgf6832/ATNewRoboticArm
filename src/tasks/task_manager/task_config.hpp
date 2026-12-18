/**
 * @file task_config.hpp
 * @brief 任务层配置数据结构
 *
 * TaskConfig 保存每个臂型的全局设备默认（tool / position_move / box_move /
 * pregrasp / joint_limits）与启动时加载的全部 Task 定义。
 * 每个任务文件自带 points / positions 与 steps；命名目标点在加载期解析为
 * 具体数值，Step 执行时不再依赖全局点表。
 */

#pragma once

#include <cstddef>
#include <map>
#include <string>
#include <vector>

#include <robot_msgs/tool_axis.hpp>

#include "context/task_targets.hpp"
#include "task_manager/payload_types.hpp"
#include "task_manager/step_types.hpp"

/// 末端执行器语义名（tool 段）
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
struct PregraspConfig {    double distance{0.10};                 ///< 沿箱外法线退出的首选距离（米）
    double search_radius{0.10};            ///< 球面搜索半径（米）
    double search_step{0.01};              ///< 搜索步长（米）
    double snapshot_drift_tolerance{0.01}; ///< box_move 重读目标与快照的允许位置差（米）
    double service_wait_s{5.0};            ///< SolveIK 服务可用等待（秒）
    double request_timeout_s{1.0};         ///< 单次 SolveIK 超时（秒）
    double search_budget_s{15.0};          ///< 全部搜索总预算（秒）
    int direction_count{8};                ///< 当前位置方向之外的球面方向数
};

/// 堆塔单层放置参数（stack 段；layer_key: 0=绿心，1=底层顶，2=中层顶）
struct StackLayerConfig {
    std::vector<double> offset;                 ///< 工具尖端相对目标面的基座系偏移（米）
    std::vector<double> orientation;            ///< 工具姿态四元数；空 = 自动对齐面法线
    double descend{0.0};                        ///< 释放前下降距离（米）
    double descend_duration{4.0};               ///< 下降时长（秒）
    std::vector<double> retreat{0.0, 0.0, 0.10}; ///< 释放后抬起/退让位移（米，基座系）
    double retreat_duration{2.0};               ///< 退让时长（秒）
};

/// 堆塔全局配置（stack 段）
struct StackConfig {
    std::map<int, StackLayerConfig> layers;     ///< layer_key -> 放置参数
};

/// 任务级循环配置：空 until_flag 表示不循环
struct TaskLoopConfig {
    std::string until_flag;              ///< 共享黑板中用于结束循环的布尔键
    bool continue_on_error{false};       ///< 单轮失败后是否恢复并继续下一轮
    std::vector<Step> recovery_steps;    ///< continue_on_error 时执行的恢复步骤
};

/// 单个 Task 文件解析后的定义
struct TaskDefinition {
    std::string name;                    ///< 任务名（与文件名一致）
    std::string description;             ///< 任务说明（可为空）
    std::string source_path;             ///< 源 YAML 路径，用于日志与报错
    TaskTargets targets;                 ///< 任务自带的命名目标点
    TaskLoopConfig loop;                 ///< 任务级循环配置
    std::vector<Step> steps;             ///< 有序步骤（循环任务中为循环体）
    std::vector<Step> post_steps;        ///< 循环正常结束后的收尾步骤
};

/**
 * @brief 每个臂型的全局配置与启动时加载的全部 Task
 */
struct TaskConfig {
    ToolConfig tool;
    BoxMoveConfig box_move;
    JointLimitConfig joint_limits;
    PregraspConfig pregrasp;
    StackConfig stack;
    std::size_t joint_count{5};      ///< 关节数（由 TaskContext 的 joints 顺序决定）
    double max_drift_deg{10.0};      ///< pos_move 默认姿态漂移告警阈值（度）
    double axis_tolerance_deg{5.0};  ///< pos_move / box_move 工具轴通过容差（度）
    std::map<std::string, PayloadSpec> payloads; ///< 命名负载库（payloads.yaml）
    std::map<std::string, TaskDefinition> tasks; ///< 任务名 -> 任务定义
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