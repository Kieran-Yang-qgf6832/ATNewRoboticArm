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

#include "steps/vision_mode/vision_mode_handler.hpp"

#include <string>

#include <rclcpp/logging.hpp>

#include "context/task_blackboard_keys.hpp"
#include "task_manager/step_fields.hpp"

namespace {

bool is_task_mode(const std::string& mode) {
    return mode == "handover" || mode == "stack";
}

} // namespace

VisionModeHandler::VisionModeHandler(IDetectionModeClient& mode_client, BoxTargetStore& target_store,
                                     TaskContext& context, rclcpp::Logger logger)
    : mode_client_(mode_client)
    , target_store_(target_store)
    , context_(context)
    , logger_(logger) {}

const StepDescriptor& VisionModeHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "vision_mode", false, false, nullptr, 0.0, {"mode"}};
    return kDescriptor;
}

bool VisionModeHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.action || usage.timeout || usage.orientation || usage.position
        || usage.max_drift || usage.ui || usage.waypoints || usage.offset || usage.tool_offset
        || usage.use_cached_snapshot || usage.places || usage.payloads || usage.frame) {
        return fail("vision_mode accepts only 'mode'");
    }
    if (!is_task_mode(step->mode)) {
        return fail("vision_mode 'mode' must be handover / stack, got '" + step->mode + "'");
    }
    return true;
}

StepResult VisionModeHandler::run(const Step& step) {
    std::string error;
    if (!mode_client_.set_detection_mode(step.mode, &error)) {
        return StepResult::failure("vision_mode: " + error);
    }
    target_store_.clear();
    context_.set_bool(task_blackboard_keys::kStackFull, false);
    RCLCPP_INFO(logger_, "vision_mode -> %s; cleared cached target snapshot", step.mode.c_str());
    return StepResult::success();
}
