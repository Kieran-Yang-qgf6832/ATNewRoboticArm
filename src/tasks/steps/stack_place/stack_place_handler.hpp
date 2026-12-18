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
 * @file stack_place_handler.hpp
 * @brief stack_place 步骤：按当前塔层放置并释放
 *
 * 使用 box_look 缓存的 stack TF 的 layer_key，从全局 stack.layers 取
 * offset / orientation / descend / retreat，执行：
 * box_move 到预备点 -> 下降 -> release -> 抬起退让。
 */

#pragma once

#include <functional>
#include <string>

#include <rclcpp/logger.hpp>

#include "context/task_context.hpp"
#include "modules/box_target.hpp"
#include "steps/common/box_motion.hpp"
#include "steps/common/cart_motion.hpp"
#include "steps/tool/tool_handler.hpp"
#include "task_manager/task_config.hpp"
#include "task_manager/step_handler.hpp"

class StackPlaceHandler : public StepHandler {
public:
    using PayloadClearer = std::function<bool(std::string*)>;

    StackPlaceHandler(TaskContext& context, BoxMotion& box_motion, CartMotion& cart_motion,
                      IToolSink& tool_sink, BoxTargetStore& target_store, const TaskConfig& config,
                      ITaskClock& clock, PayloadClearer clear_payload, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    TaskContext& context_;
    BoxMotion& box_motion_;
    CartMotion& cart_motion_;
    BoxTargetStore& target_store_;
    const TaskConfig& config_;
    ITaskClock& clock_;
    PayloadClearer clear_payload_;
    ToolHandler tool_;
    rclcpp::Logger logger_;
};
