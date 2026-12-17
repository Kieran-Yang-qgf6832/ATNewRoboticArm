// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include "steps/handover_select/handover_select_handler.hpp"

#include <cctype>
#include <iostream>
#include <string>

#include <rclcpp/logging.hpp>

#include "context/task_blackboard_keys.hpp"
#include "task_manager/step_fields.hpp"

namespace {

std::string trim_copy(const std::string& text) {
    std::size_t begin = 0;
    while (begin < text.size() && std::isspace(static_cast<unsigned char>(text[begin]))) {
        ++begin;
    }
    std::size_t end = text.size();
    while (end > begin && std::isspace(static_cast<unsigned char>(text[end - 1]))) {
        --end;
    }
    return text.substr(begin, end - begin);
}

} // namespace

HandoverSelectHandler::HandoverSelectHandler(TaskContext& context, IConsoleInputFactory* console_input_factory,
                                             ITaskClock& clock, rclcpp::Logger logger)
    : context_(context)
    , console_input_factory_(console_input_factory)
    , clock_(clock)
    , logger_(logger) {}

const StepDescriptor& HandoverSelectHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "handover_select", false, false, nullptr, 0.0, {"duration", "tolerance", "payloads"}};
    return kDescriptor;
}

bool HandoverSelectHandler::validate(Step* step, std::string* error) const {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (step == nullptr) {
        return fail("internal error: null step");
    }
    const StepFieldUsage usage(*step);
    if (usage.to || usage.target || usage.offset || usage.action || usage.mode || usage.timeout
        || usage.orientation || usage.frame
        || usage.tool_offset || usage.ui || usage.position || usage.max_drift || usage.waypoints
        || usage.places) {
        return fail("handover_select accepts only 'duration' / 'tolerance'");
    }
    if (step->duration < 0.0) {
        return fail("handover_select 'duration' must be non-negative");
    }
    return true;
}

StepResult HandoverSelectHandler::run(const Step& step) {

    if (console_input_factory_ == nullptr) {
        RCLCPP_ERROR(logger_, "handover_select: console input factory is unavailable");
        return StepResult::failure("handover_select: console input factory is unavailable");
    }
    if (!console_) {
        console_ = console_input_factory_->create_terminal();
    }
    if (!console_) {
        RCLCPP_ERROR(logger_, "handover_select: cannot create terminal input");
        return StepResult::failure("handover_select: cannot create terminal input");
    }

    while (clock_.ros_ok()) {
        const int big_done = context_.get_int(task_blackboard_keys::kHandoverBigDone, 0);
        const int sky_done = context_.get_int(task_blackboard_keys::kHandoverSkyDone, 0);
        std::cout << "\n[handover] 已完成：大地块 " << big_done << "/2，天空块 " << sky_done
                  << "/2\n[handover] 请选择目标：1=大地块 2=天空块 q=退出 > " << std::flush;

        while (clock_.ros_ok()) {
            console_->pump_events();
            std::string line;
            while (console_->try_pop_line(&line)) {
                line = trim_copy(line);
                if (line.empty()) {
                    std::cout << "[handover] 请输入 1、2 或 q > " << std::flush;
                    continue;
                }
                if (line == "q" || line == "Q" || line == "quit" || line == "exit") {
                    context_.set_bool(task_blackboard_keys::kHandoverQuit, true);
                    return StepResult::success();
                }
                if (line == "1" || line == "2") {
                    const bool is_big = (line == "1");
                    const int done    = is_big ? big_done : sky_done;
                    if (done >= 2) {
                        std::cout << "[handover] " << (is_big ? "大地块" : "天空块")
                                  << "已满（最多两层），请选择其他目标。\n";
                        break;
                    }
                    if (!is_big && done == 1) {
                        std::cout << "[handover] 注意：第二块天空块在远侧，若 IK 不可达本轮会失败并回到菜单。\n";
                    }
                    const std::string category = is_big ? "big" : "sky";
                    const auto payload_it      = step.payloads.find(category);
                    if (payload_it == step.payloads.end()) {
                        RCLCPP_ERROR(
                            logger_, "handover_select: category '%s' 没有配置负载参数（payloads）", category.c_str());
                        return StepResult::failure(
                            "handover_select: no payload configured for category '" + category + "'");
                    }
                    context_.set_payload(payload_it->second);
                    context_.set_string(task_blackboard_keys::kHandoverCategory, category);
                    context_.set_string(
                        task_blackboard_keys::kHandoverTargetFrame,
                        is_big ? "target_face_big" : "target_face_sky");
                    return StepResult::success();
                }
                std::cout << "[handover] 输入无效，请输入 1、2 或 q > " << std::flush;
            }
            if (console_->eof()) {
                std::cout << "\n[handover] 终端输入结束，退出。\n";
                context_.set_bool(task_blackboard_keys::kHandoverQuit, true);
                return StepResult::success();
            }
            clock_.sleep_with_spin(0.05);
        }
    }
    return StepResult::success();
}