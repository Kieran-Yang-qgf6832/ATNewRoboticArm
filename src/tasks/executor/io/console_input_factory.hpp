/**
 * @file console_input_factory.hpp
 * @brief Qt 控制台输入源的创建入口（Qt-free 声明）
 *
 * tasks_core 只依赖本声明；实现位于 tasks_console_ui 库，避免核心库链接 Qt。
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "io/console_input.hpp"

std::unique_ptr<IConsoleInput> create_qt_console_input(const std::vector<std::string>& joint_names,
                                                       const std::vector<double>& joint_min,
                                                       const std::vector<double>& joint_max, double max_step_rad,
                                                       double default_duration);