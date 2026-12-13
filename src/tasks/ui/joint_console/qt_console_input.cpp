#include "ui/joint_console/qt_console_input.hpp"

#include <utility>

#include "ui/joint_console/console_input_ui.hpp"

QtConsoleInput::QtConsoleInput(const std::vector<std::string>& joint_names, const std::vector<double>& joint_min,
                               const std::vector<double>& joint_max, double max_step_rad, double default_duration)
    : queue_(std::make_shared<LineQueue>()) {
    std::shared_ptr<LineQueue> queue = queue_;
    ui_ = std::make_unique<JointConsoleUi>(
        joint_names, joint_min, joint_max, max_step_rad, default_duration,
        [queue](const std::string& line) {
            std::lock_guard<std::mutex> lock(queue->mutex);
            queue->lines.push_back(line);
        });
}

QtConsoleInput::~QtConsoleInput() = default;

bool QtConsoleInput::try_pop_line(std::string* line) {
    std::lock_guard<std::mutex> lock(queue_->mutex);
    if (queue_->lines.empty()) {
        return false;
    }
    *line = queue_->lines.front();
    queue_->lines.pop_front();
    return true;
}

void QtConsoleInput::pump_events() {
    if (ui_) {
        ui_->process_events();
    }
}

void QtConsoleInput::set_current_positions(const std::vector<double>& positions) {
    if (ui_) {
        ui_->set_current_positions(positions);
    }
}

void QtConsoleInput::set_moving(bool moving) {
    if (ui_) {
        ui_->set_moving(moving);
    }
}

void QtConsoleInput::set_status(const std::string& text, bool error) {
    if (ui_) {
        ui_->set_status(text, error);
    }
}

bool QtConsoleInput::closed() const {
    return ui_ && ui_->closed();
}

bool QtConsoleInput::available() const {
    return ui_ && ui_->available();
}

std::string QtConsoleInput::error() const {
    if (!ui_) {
        return "Qt UI is not constructed";
    }
    return ui_->error();
}

bool QtConsoleInput::begin(const std::vector<double>& current_positions, std::string* error) {
    if (!available()) {
        if (error != nullptr) {
            *error = this->error();
        }
        return false;
    }
    ui_->set_current_positions(current_positions);
    ui_->sync_targets_to_current();
    ui_->show();
    return true;
}

void QtConsoleInput::end() {
    if (ui_) {
        ui_->hide();
    }
}