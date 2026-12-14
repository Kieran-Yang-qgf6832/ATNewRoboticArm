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
 * @file place_back_handler.hpp
 * @brief place_back 步骤：按共享数据中的块种类与层号，把已吸附的块放到后方
 */

#pragma once

#include <string>
#include <vector>

#include <rclcpp/logger.hpp>

#include "context/task_context.hpp"
#include "steps/common/cart_motion.hpp"
#include "steps/common/clock.hpp"
#include "steps/common/joint_motion.hpp"
#include "steps/tool/tool_handler.hpp"
#include "task_manager/step_handler.hpp"

class PlaceBackHandler : public StepHandler {
public:
    PlaceBackHandler(TaskContext& context, JointMotion& joint_motion, CartMotion& cart_motion, IToolSink& tool_sink,
                     const TaskConfig& config, ITaskClock& clock, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    TaskContext& context_;
    JointMotion& joint_motion_;
    CartMotion& cart_motion_;
    const TaskConfig& config_;
    ToolHandler tool_;
    ITaskClock& clock_;
    rclcpp::Logger logger_;
};