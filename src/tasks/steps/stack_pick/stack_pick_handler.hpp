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
 * @file stack_pick_handler.hpp
 * @brief stack_pick 步骤：按当前塔层抓取源块并抬升
 *
 * 读取 box_look 缓存的 stack TF layer_key：
 * - 0 / 1：抓大地块；
 * - 2：抓天空块。
 * 抓取关节点来自任务 YAML 的 places["<layer>"]，包含 above / grasp / payload / lift。
 */

#pragma once

#include <functional>
#include <string>

#include <rclcpp/logger.hpp>

#include "context/task_context.hpp"
#include "modules/box_target.hpp"
#include "steps/common/cart_motion.hpp"
#include "steps/common/joint_motion.hpp"
#include "steps/tool/tool_handler.hpp"
#include "task_manager/task_config.hpp"
#include "task_manager/step_handler.hpp"

class StackPickHandler : public StepHandler {
public:
    using PayloadApplier = std::function<bool(const PayloadSpec&, std::string*)>;

    StackPickHandler(TaskContext& context, BoxTargetStore& target_store, JointMotion& joint_motion,
                     CartMotion& cart_motion, IToolSink& tool_sink, const TaskConfig& config,
                     ITaskClock& clock, PayloadApplier apply_payload, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    TaskContext& context_;
    BoxTargetStore& target_store_;
    JointMotion& joint_motion_;
    CartMotion& cart_motion_;
    const TaskConfig& config_;
    ITaskClock& clock_;
    PayloadApplier apply_payload_;
    ToolHandler tool_;
    rclcpp::Logger logger_;
};
