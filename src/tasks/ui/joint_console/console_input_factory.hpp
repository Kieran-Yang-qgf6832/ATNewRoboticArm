/**
 * @file console_input_factory.hpp
 * @brief joint_console 输入源工厂接口与 Qt 实现创建入口
 *
 * tasks_core 只依赖本接口；Qt 实现位于 tasks_console_ui 库，避免核心库链接 Qt。
 */

#pragma once

#include <memory>
#include <string>
#include <vector>

#include "ui/joint_console/console_input.hpp"

/// Qt UI 创建参数（由 JointConsoleMotion 的配置填充）
struct ConsoleUiOptions {
    std::vector<std::string> joint_names;
    std::vector<double> joint_min;
    std::vector<double> joint_max;
    double max_step_rad{0.0};
};

/// 输入源工厂：Step 只依赖接口，不直接 new 具体实现
class IConsoleInputFactory {
public:
    virtual ~IConsoleInputFactory() = default;

    /// 创建终端 stdin 输入源
    virtual std::unique_ptr<IConsoleInput> create_terminal() = 0;

    /// 创建 Qt 输入源；default_duration 为步骤默认执行时间（秒）
    virtual std::unique_ptr<IConsoleInput> create_ui(const ConsoleUiOptions& options, double default_duration) = 0;
};

std::unique_ptr<IConsoleInput> create_qt_console_input(const std::vector<std::string>& joint_names,
                                                       const std::vector<double>& joint_min,
                                                       const std::vector<double>& joint_max, double max_step_rad,
                                                       double default_duration);