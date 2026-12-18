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
 * @file vision_mode_handler.hpp
 * @brief vision_mode 步骤：切换交接区 / 堆塔视觉模式
 *
 * 只切换检测器的输出模式并清空任务侧目标缓存，不等待目标有效。
 * 交接区可能只剩大地块或只剩天空块，堆塔满塔时 stack TF 本来就是 invalid，
 * 强制等待 valid 会卡死；后续 box_look / box_pregrasp 自己会等待并报错。
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>

#include "context/step_interfaces.hpp"
#include "context/task_context.hpp"
#include "modules/box_target.hpp"
#include "task_manager/step_handler.hpp"

class VisionModeHandler : public StepHandler {
public:
    VisionModeHandler(IDetectionModeClient& mode_client, BoxTargetStore& target_store,
                      TaskContext& context, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    IDetectionModeClient& mode_client_;
    BoxTargetStore& target_store_;
    TaskContext& context_;
    rclcpp::Logger logger_;
};
