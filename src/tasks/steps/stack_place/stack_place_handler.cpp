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

#include "steps/stack_place/stack_place_handler.hpp"

#include <cmath>
#include <string>
#include <utility>

#include <rclcpp/logging.hpp>

#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

namespace {

bool is_zero(const std::vector<double>& values) {
    for (const double value : values) {
        if (std::abs(value) > 1e-9) {
            return false;
        }
    }
    return true;
}

} // namespace

StackPlaceHandler::StackPlaceHandler(TaskContext& context, BoxMotion& box_motion,
                                     CartMotion& cart_motion, IToolSink& tool_sink,
                                     BoxTargetStore& target_store, const TaskConfig& config,
                                     ITaskClock& clock, PayloadClearer clear_payload,
                                     rclcpp::Logger logger)
    : context_(context)
    , box_motion_(box_motion)
    , cart_motion_(cart_motion)
    , target_store_(target_store)
    , config_(config)
    , clock_(clock)
    , clear_payload_(std::move(clear_payload))
    , tool_(tool_sink, config.tool, logger)
    , logger_(logger) {}

const StepDescriptor& StackPlaceHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "stack_place", false, false, nullptr, step_defaults::kBoxTolerance,
        {"duration", "tolerance"}};
    return kDescriptor;
}

bool StackPlaceHandler::validate(Step* step, std::string* error) const {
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
        || usage.orientation || usage.frame || usage.tool_offset || usage.ui || usage.position
        || usage.max_drift || usage.waypoints || usage.use_cached_snapshot || usage.places
        || usage.payloads) {
        return fail("stack_place accepts only 'duration' / 'tolerance'");
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kBoxTolerance;
    }
    return true;
}

StepResult StackPlaceHandler::run(const Step& step) {
    BoxTargetSnapshot snapshot;
    if (!target_store_.peek(&snapshot) || !snapshot.valid) {
        return StepResult::failure(
            "stack_place: no cached stack target; run box_look frame=target_face_stack first");
    }
    if (snapshot.layer_key < 0) {
        return StepResult::failure(
            "stack_place: invalid layer_key " + std::to_string(snapshot.layer_key));
    }
    const auto layer_it = config_.stack.layers.find(snapshot.layer_key);
    if (layer_it == config_.stack.layers.end()) {
        return StepResult::failure(
            "stack_place: no stack.layers[" + std::to_string(snapshot.layer_key)
            + "] in global config");
    }
    const StackLayerConfig& layer = layer_it->second;
    const double tolerance = step.tolerance > 0.0 ? step.tolerance : step_defaults::kBoxTolerance;

    Step box_step;
    box_step.type               = "box_move";
    box_step.frame              = snapshot.frame;
    box_step.use_cached_snapshot = true;
    box_step.tool_offset        = config_.box_move.tool_offset;
    box_step.has_tool_offset    = true;
    box_step.offset             = layer.offset;
    box_step.orientation        = layer.orientation;
    box_step.duration           = step.duration > 0.0 ? step.duration : 4.0;
    box_step.tolerance          = tolerance;
    RCLCPP_INFO(
        logger_, "stack_place: layer %d, approach via offset [%.3f %.3f %.3f]",
        snapshot.layer_key, layer.offset.size() > 0 ? layer.offset[0] : 0.0,
        layer.offset.size() > 1 ? layer.offset[1] : 0.0,
        layer.offset.size() > 2 ? layer.offset[2] : 0.0);
    const StepResult approach = box_motion_.run_box_move(box_step);
    if (!approach.ok) {
        return StepResult::failure("stack_place approach: " + approach.message);
    }
    clock_.sleep_with_spin(0.3);

    if (layer.descend > 0.0) {
        Step descend_step;
        descend_step.type      = "cart_move";
        descend_step.duration  = layer.descend_duration;
        descend_step.tolerance = 0.02;
        descend_step.offset    = {0.0, 0.0, -layer.descend};
        const StepResult descend = cart_motion_.run_task_space_move(descend_step, "cart_traj");
        if (!descend.ok) {
            return StepResult::failure("stack_place descend: " + descend.message);
        }
    }
    clock_.sleep_with_spin(0.5);

    Step release_step;
    release_step.type   = "tool";
    release_step.action = config_.tool.off;
    std::string tool_error;
    if (!tool_.validate(&release_step, &tool_error)) {
        return StepResult::failure("stack_place release: " + tool_error);
    }
    const StepResult release = tool_.run(release_step);
    if (!release.ok) {
        return StepResult::failure("stack_place release: " + release.message);
    }
    context_.clear_payload();
    if (clear_payload_) {
        std::string clear_error;
        if (!clear_payload_(&clear_error)) {
            RCLCPP_WARN(logger_, "stack_place: failed to clear controller payload: %s",
                        clear_error.c_str());
        }
    }
    clock_.sleep_with_spin(0.5);

    if (!is_zero(layer.retreat)) {
        Step retreat_step;
        retreat_step.type      = "cart_move";
        retreat_step.duration  = layer.retreat_duration;
        retreat_step.tolerance = 0.02;
        retreat_step.offset    = layer.retreat;
        const StepResult retreat = cart_motion_.run_task_space_move(retreat_step, "cart_traj");
        if (!retreat.ok) {
            return StepResult::failure("stack_place retreat: " + retreat.message);
        }
    }
    clock_.sleep_with_spin(0.3);
    return StepResult::success();
}
