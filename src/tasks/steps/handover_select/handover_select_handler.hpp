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

/**
 * @file handover_select_handler.hpp
 * @brief handover_select 步骤：终端选择本轮抓取的块种类并写入共享数据
 */

#pragma once

#include <memory>
#include <string>

#include <rclcpp/logger.hpp>

#include "context/task_context.hpp"
#include "steps/common/clock.hpp"
#include "task_manager/step_handler.hpp"
#include "ui/joint_console/console_input_factory.hpp"

class HandoverSelectHandler : public StepHandler {
public:
    HandoverSelectHandler(TaskContext& context, IConsoleInputFactory* console_input_factory, ITaskClock& clock,
                          rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    TaskContext& context_;
    IConsoleInputFactory* console_input_factory_{nullptr};
    ITaskClock& clock_;
    rclcpp::Logger logger_;
    std::unique_ptr<IConsoleInput> console_;
};