/**
 * @file task_config_loader.hpp
 * @brief tasks.yaml 与步骤默认配置的加载、合并与校验
 *
 * 加载分两段：
 * 1. load_globals 解析 points/positions/tool/position_move/box_move/joint_limits；
 * 2. 处理器构造完成后，load_sequences 解析序列、应用 step 默认值并调用
 *    handler::validate。
 *
 * 配置优先级：step 默认 < tasks.yaml 全局配置 < 序列步骤字段。
 */

#pragma once

#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "config/task_config.hpp"
#include "step_registry.hpp"

struct TaskConfigLoaderOptions {
    std::string steps_dir;             ///< 安装后的 config/steps 目录；为空则跳过 step 默认值
    std::vector<std::string> joints;   ///< 关节顺序（来自 TaskContext）
};

class TaskConfigLoader {
public:
    explicit TaskConfigLoader(TaskConfigLoaderOptions options);

    /// 读取 YAML 文件
    bool read_file(const std::string& path, YAML::Node* root, std::string* error) const;

    /// 解析跨步骤共享段并重置 TaskConfig
    bool load_globals(const YAML::Node& root, TaskConfig* config, std::string* error) const;

    /// 解析序列、应用 step 默认值并校验
    bool load_sequences(const YAML::Node& root, const StepRegistry& registry, TaskConfig* config,
                        std::string* error) const;

private:
    bool load_step_defaults(const std::string& type, const StepRegistry& registry, Step* defaults, bool* found,
                            std::string* error) const;

    TaskConfigLoaderOptions options_;
};