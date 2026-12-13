#include "ui/joint_console/stdin_console_input.hpp"

#include <iostream>
#include <thread>
#include <utility>

StdinConsoleInput::StdinConsoleInput()
    : state_(std::make_shared<State>()) {
    std::shared_ptr<State> state = state_;
    std::thread([state]() {
        std::string line;
        while (std::getline(std::cin, line)) {
            std::lock_guard<std::mutex> lock(state->mutex);
            state->lines.push_back(line);
        }
        state->eof.store(true);
    }).detach();
}

bool StdinConsoleInput::try_pop_line(std::string* line) {
    std::lock_guard<std::mutex> lock(state_->mutex);
    if (state_->lines.empty()) {
        return false;
    }
    *line = state_->lines.front();
    state_->lines.pop_front();
    return true;
}

bool StdinConsoleInput::eof() const {
    return state_->eof.load();
}