/**
 * @file task_mapping_factory.hpp
 * @brief 按臂型 profile 字符串构造任务空间映射
 *
 * 控制器 FSM 与 SolveIK 服务必须使用同一套映射选择规则，避免两份实现漂移。
 */

#pragma once

#include <memory>
#include <string>

#include "task.hpp"

/**
 * @brief 构造任务空间映射
 * @param task_mapping full_6dof / tool_axis_5d / xyz_q4 / xz_axis2d
 * @param tool_axis_name plus_x..minus_z
 * @return 映射实例
 * @throws std::runtime_error 参数非法
 */
std::shared_ptr<TaskMapping> make_task_mapping(const std::string& task_mapping, const std::string& tool_axis_name);