/**
 * @file task_blackboard.hpp
 * @brief Task 级黑板：失败原因与警告计数
 */

#pragma once

#include <string>

struct TaskBlackboard {
    bool failed{false};
    std::string failure_message;
    int warning_count{0};
};