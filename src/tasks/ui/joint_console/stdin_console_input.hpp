/**
 * @file stdin_console_input.hpp
 * @brief 终端 stdin 输入源
 *
 * 分离线程整行读 stdin，主线程非阻塞取行；状态由 shared_ptr 持有，对象析构
 * 后阻塞在 getline 的线程仍可安全退出，进程结束时由操作系统回收。
 */

#pragma once

#include <atomic>
#include <deque>
#include <memory>
#include <mutex>
#include <string>

#include "ui/joint_console/console_input.hpp"

class StdinConsoleInput : public IConsoleInput {
public:
    StdinConsoleInput();

    bool try_pop_line(std::string* line) override;

    void pump_events() override {}

    bool eof() const override;

    bool is_ui() const override { return false; }

private:
    struct State {
        mutable std::mutex mutex;
        std::deque<std::string> lines;
        std::atomic<bool> eof{false};
    };

    std::shared_ptr<State> state_;
};