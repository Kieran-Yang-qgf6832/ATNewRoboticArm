/**
 * @file task_blackboard.hpp
 * @brief Task 级黑板：失败原因、警告计数与跨步骤共享的类型化键值数据
 */

#pragma once

#include <map>
#include <string>

struct TaskBlackboard {
    bool failed{false};
    std::string failure_message;
    int warning_count{0};

    std::map<std::string, bool> bools;
    std::map<std::string, int> ints;
    std::map<std::string, std::string> strings;
};