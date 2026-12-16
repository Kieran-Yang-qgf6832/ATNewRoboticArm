/**
 * @file task_config_loader.hpp
 * @brief 任务入口、每臂型全局默认与一任务一文件配置的加载、合并与校验
 *
 * 加载分三段：
 * 1. 读入口文件（config/tasks.yaml 或 tasks_4dof.yaml），解析 global_config 与 task_dir；
 * 2. 解析全局设备默认（tool / position_move / box_move / pregrasp / joint_limits）；
 * 3. 扫描 task_dir 下的每个任务文件，解析 points / positions 与 steps，解析命名目标点，
 *    应用 step 默认值并调用 handler::validate。
 *
 * 配置优先级：step 默认 < 全局配置 < 任务步骤字段。
 */

#pragma once

#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "task_manager/task_config.hpp"
#include "task_manager/step_registry.hpp"

struct TaskConfigLoaderOptions {
    std::string steps_dir;             ///< 安装后的 config/steps 目录；为空则跳过 step 默认值
    std::vector<std::string> joints;   ///< 关节顺序（来自 TaskContext）
    /// 安全字段硬上限（加载期拒绝普通配置超过这些值）
    double max_axis_tolerance_deg{10.0};
    double max_drift_deg{30.0};
    /// 诊断性放宽：仅允许 runner 运行时参数注入；0 = 不覆盖
    double debug_axis_tolerance_deg{0.0};
    double debug_box_tolerance{0.0};
};

class TaskConfigLoader {
public:
    explicit TaskConfigLoader(TaskConfigLoaderOptions options);

    /// 读取 YAML 文件
    bool read_file(const std::string& path, YAML::Node* root, std::string* error) const;

    /**
     * @brief 读取任务入口并解析该臂型的全局配置（不加载任务文件）
     * @param entry_path config/tasks.yaml 或 config/tasks_4dof.yaml
     * @param config     输出：全局配置（tasks 为空）
     * @param error      输出：失败原因
     */
    bool load_entry_globals(const std::string& entry_path, TaskConfig* config, std::string* error) const;

    /**
     * @brief 扫描入口指向的 task_dir 并加载全部任务
     * @param entry_path config/tasks.yaml 或 config/tasks_4dof.yaml
     * @param registry   已注册全部 handler 的步骤注册表
     * @param config     输入输出：全局配置已由 load_entry_globals 填充，输出 tasks
     * @param error      输出：失败原因
     */
    bool load_tasks(const std::string& entry_path, const StepRegistry& registry, TaskConfig* config,
                    std::string* error) const;

    /**
     * @brief 读取任务入口并加载该臂型的全局配置与全部任务
     * @param entry_path config/tasks.yaml 或 config/tasks_4dof.yaml
     * @param registry   已注册全部 handler 的步骤注册表
     * @param config     输出：全局配置与任务定义
     * @param error      输出：失败原因
     */
    bool load_entry(const std::string& entry_path, const StepRegistry& registry, TaskConfig* config,
                    std::string* error) const;

    /// 解析跨步骤共享段并重置 TaskConfig（不包含 tasks）
    bool load_globals(const YAML::Node& root, TaskConfig* config, std::string* error) const;

private:
    bool load_task_file(const std::string& path, const StepRegistry& registry,
                        const std::map<std::string, PayloadSpec>& payload_library, TaskDefinition* task,
                        std::string* error) const;

    bool load_payloads(const std::string& path, TaskConfig* config, std::string* error) const;

    bool load_step_defaults(const std::string& type, const StepRegistry& registry, Step* defaults, bool* found,
                            std::string* error) const;

    TaskConfigLoaderOptions options_;
};