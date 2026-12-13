/**
 * @file task_targets.hpp
 * @brief Task 级命名目标点解析结果
 */

#pragma once

#include <map>
#include <string>
#include <vector>

struct TaskTargets {
    std::map<std::string, std::vector<double>> points;    ///< joint_move 的命名关节目标点
    std::map<std::string, std::vector<double>> positions; ///< pos_move 的命名基座系目标点
};