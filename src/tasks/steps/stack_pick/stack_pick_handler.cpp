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

#include "steps/stack_pick/stack_pick_handler.hpp"

#include <cstddef>
#include <string>
#include <utility>

#include <rclcpp/logging.hpp>

#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

namespace {

constexpr double kAboveDuration = 6.0;
constexpr double kGraspDuration = 3.0;
constexpr double kLiftDuration  = 2.0;
constexpr double kTransferDuration = 6.0;

const PlacePose* select_pose(const Step& step, int layer, std::string* error) {
    const auto it = step.places.find(std::to_string(layer));
    if (it == step.places.end() || it->second.empty()) {
        if (error != nullptr) {
            *error = "stack_pick: task YAML is missing places['" + std::to_string(layer) + "']";
        }
        return nullptr;
    }
    return &it->second.front();
}

} // namespace

StackPickHandler::StackPickHandler(TaskContext& context, BoxTargetStore& target_store,
                                   JointMotion& joint_motion, CartMotion& cart_motion,
                                   IToolSink& tool_sink, const TaskConfig& config, ITaskClock& clock,
                                   PayloadApplier apply_payload, rclcpp::Logger logger)
    : context_(context)
    , target_store_(target_store)
    , joint_motion_(joint_motion)
    , cart_motion_(cart_motion)
    , config_(config)
    , clock_(clock)
    , apply_payload_(std::move(apply_payload))
    , tool_(tool_sink, config.tool, logger)
    , logger_(logger) {}

const StepDescriptor& StackPickHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "stack_pick", false, false, nullptr, step_defaults::kBoxTolerance,
        {"duration", "tolerance", "places"}};
    return kDescriptor;
}

bool StackPickHandler::validate(Step* step, std::string* error) const {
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
        || usage.max_drift || usage.waypoints || usage.use_cached_snapshot || usage.payloads) {
        return fail("stack_pick accepts only 'duration' / 'tolerance' / 'places'");
    }
    for (const char* layer : {"0", "1", "2"}) {
        const auto it = step->places.find(layer);
        if (it == step->places.end() || it->second.empty()) {
            return fail(std::string("stack_pick requires places['") + layer + "']");
        }
        const PlacePose& pose = it->second.front();
        if (pose.above.size() != config_.joint_count) {
            return fail(std::string("stack_pick places['") + layer + "'].above needs "
                        + std::to_string(config_.joint_count) + " joint values");
        }
        if (pose.grasp.size() != config_.joint_count) {
            return fail(std::string("stack_pick places['") + layer + "'].grasp needs "
                        + std::to_string(config_.joint_count) + " joint values");
        }
        if (!pose.transfer.empty() && pose.transfer.size() != config_.joint_count) {
            return fail(std::string("stack_pick places['") + layer + "'].transfer needs "
                        + std::to_string(config_.joint_count) + " joint values");
        }
        if (pose.payload.empty()) {
            return fail(std::string("stack_pick places['") + layer + "'].payload must not be empty");
        }
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kBoxTolerance;
    }
    return true;
}

StepResult StackPickHandler::run(const Step& step) {
    BoxTargetSnapshot snapshot;
    if (!target_store_.peek(&snapshot) || !snapshot.valid) {
        return StepResult::failure(
            "stack_pick: no cached stack target; run box_look frame=target_face_stack first");
    }
    if (snapshot.layer_key < 0 || snapshot.layer_key > 2) {
        return StepResult::failure(
            "stack_pick: invalid layer_key " + std::to_string(snapshot.layer_key));
    }
    std::string pose_error;
    const PlacePose* pose = select_pose(step, snapshot.layer_key, &pose_error);
    if (pose == nullptr) {
        return StepResult::failure(pose_error);
    }

    const double tolerance = step.tolerance > 0.0 ? step.tolerance : step_defaults::kBoxTolerance;
    Step joint_step;
    joint_step.type      = "joint_move";
    joint_step.duration  = step.duration > 0.0 ? step.duration : kAboveDuration;
    joint_step.tolerance = tolerance;
    joint_step.target    = pose->above;
    RCLCPP_INFO(logger_, "stack_pick: layer %d, moving above pick point", snapshot.layer_key);
    const StepResult approach = joint_motion_.run_joint_move(joint_step);
    if (!approach.ok) {
        return StepResult::failure("stack_pick above: " + approach.message);
    }
    clock_.sleep_with_spin(0.5);

    joint_step.duration = kGraspDuration;
    joint_step.target   = pose->grasp;
    RCLCPP_INFO(logger_, "stack_pick: layer %d, moving to grasp point", snapshot.layer_key);
    const StepResult grasp = joint_motion_.run_joint_move(joint_step);
    if (!grasp.ok) {
        return StepResult::failure("stack_pick grasp: " + grasp.message);
    }
    clock_.sleep_with_spin(0.3);

    const auto payload_it = config_.payloads.find(pose->payload);
    if (payload_it == config_.payloads.end()) {
        return StepResult::failure(
            "stack_pick: unknown payload '" + pose->payload + "' in places['"
            + std::to_string(snapshot.layer_key) + "']");
    }
    std::string payload_error;
    if (apply_payload_ && !apply_payload_(payload_it->second, &payload_error)) {
        return StepResult::failure("stack_pick payload: " + payload_error);
    }
    context_.set_payload(payload_it->second);

    Step tool_step;
    tool_step.type   = "tool";
    tool_step.action = config_.tool.on;
    std::string tool_error;
    if (!tool_.validate(&tool_step, &tool_error)) {
        return StepResult::failure("stack_pick suck: " + tool_error);
    }
    const StepResult suck = tool_.run(tool_step);
    if (!suck.ok) {
        return StepResult::failure("stack_pick suck: " + suck.message);
    }
    clock_.sleep_with_spin(0.5);

    if (pose->lift > 0.0) {
        Step lift_step;
        lift_step.type      = "cart_move";
        lift_step.duration  = kLiftDuration;
        lift_step.tolerance = 0.02;
        lift_step.offset    = {0.0, 0.0, pose->lift};
        const StepResult lift = cart_motion_.run_task_space_move(lift_step, "cart_traj");
        if (!lift.ok) {
            return StepResult::failure("stack_pick lift: " + lift.message);
        }
    }
    clock_.sleep_with_spin(0.5);

    if (!pose->transfer.empty()) {
        joint_step.duration = kTransferDuration;
        joint_step.target   = pose->transfer;
        RCLCPP_INFO(logger_, "stack_pick: layer %d, moving to transfer point", snapshot.layer_key);
        const StepResult transfer = joint_motion_.run_joint_move(joint_step);
        if (!transfer.ok) {
            return StepResult::failure("stack_pick transfer: " + transfer.message);
        }
        clock_.sleep_with_spin(0.5);
    }
    return StepResult::success();
}
