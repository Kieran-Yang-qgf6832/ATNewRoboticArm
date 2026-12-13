/**
 * @file console_input.hpp
 * @brief joint_console 的输入源接口
 *
 * 终端 stdin 与 Qt 窗口是平级实现：joint_console 运动组件只依赖本接口，
 * 通过 try_pop_line 取输入、pump_events 驱动 UI、set_* 更新界面状态。
 */

#pragma once

#include <string>
#include <vector>

class IConsoleInput {
public:
    virtual ~IConsoleInput() = default;

    /**
     * @brief 非阻塞取一行输入
     * @param line 输出：一行文本
     * @return true 取到输入；false 当前没有输入
     */
    virtual bool try_pop_line(std::string* line) = 0;

    /// 泵一次事件队列（终端实现为空）
    virtual void pump_events() = 0;

    /// 更新实时当前角度（弧度）
    virtual void set_current_positions(const std::vector<double>& /*positions*/) {}

    /// 运动中禁用执行、启用停止
    virtual void set_moving(bool /*moving*/) {}

    /// 状态栏文本；error=true 显示红色
    virtual void set_status(const std::string& /*text*/, bool /*error*/) {}

    /// 输入源是否已被用户关闭（终端实现恒为 false）
    virtual bool closed() const { return false; }

    /// 输入源是否已 EOF（Qt 实现恒为 false）
    virtual bool eof() const { return false; }

    /// 是否为 Qt UI（影响提示文案）
    virtual bool is_ui() const { return false; }

    /// 输入源是否可用（Qt 无 DISPLAY 时为 false）
    virtual bool available() const { return true; }

    /// 不可用原因
    virtual std::string error() const { return {}; }

    /// 开始交互（Qt 实现会显示窗口）
    virtual bool begin(const std::vector<double>& current_positions, std::string* error) {
        (void)current_positions;
        (void)error;
        return true;
    }

    /// 结束交互（Qt 实现会隐藏窗口）
    virtual void end() {}
};