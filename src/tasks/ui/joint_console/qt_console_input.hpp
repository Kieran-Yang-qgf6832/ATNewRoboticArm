/**
 * @file qt_console_input.hpp
 * @brief Qt5 窗口输入源
 */

#pragma once

#include <deque>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "ui/joint_console/console_input.hpp"

class JointConsoleUi;

class QtConsoleInput : public IConsoleInput {
public:
    QtConsoleInput(const std::vector<std::string>& joint_names, const std::vector<double>& joint_min,
                   const std::vector<double>& joint_max, double max_step_rad, double default_duration);

    ~QtConsoleInput() override;

    bool try_pop_line(std::string* line) override;

    void pump_events() override;

    void set_current_positions(const std::vector<double>& positions) override;

    void set_moving(bool moving) override;

    void set_status(const std::string& text, bool error) override;

    bool closed() const override;

    bool eof() const override { return false; }

    bool is_ui() const override { return true; }

    bool available() const override;

    std::string error() const override;

    bool begin(const std::vector<double>& current_positions, std::string* error) override;

    void end() override;

private:
    struct LineQueue {
        std::mutex mutex;
        std::deque<std::string> lines;
    };

    std::shared_ptr<LineQueue> queue_;
    std::unique_ptr<JointConsoleUi> ui_;
};