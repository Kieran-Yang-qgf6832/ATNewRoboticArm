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

#include "steps/place_back/place_back_handler.hpp"

#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>

#include "context/task_blackboard_keys.hpp"
#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

namespace {

constexpr double kApproachDuration = 8.0;
constexpr double kDescendDuration  = 3.0;
constexpr double kRetractDuration  = 8.0;
constexpr double kReadyDuration    = 6.0;

} // namespace

PlaceBackHandler::PlaceBackHandler(TaskContext& context, JointMotion& joint_motion, CartMotion& cart_motion,
                                   IToolSink& tool_sink, const TaskConfig& config, ITaskClock& clock,
                                   rclcpp::Logger logger)
    : context_(context)
    , joint_motion_(joint_motion)
    , cart_motion_(cart_motion)
    , config_(config)
    , tool_(tool_sink, config.tool, logger)
    , clock_(clock)
    , logger_(logger) {}

const StepDescriptor& PlaceBackHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "place_back", false, false, nullptr, 0.05, {"duration", "tolerance", "places"}};
    return kDescriptor;
}

bool PlaceBackHandler::validate(Step* step, std::string* error) const {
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
        || usage.tool_offset || usage.ui || usage.position || usage.max_drift || usage.waypoints) {
        return fail("place_back accepts only 'duration' / 'tolerance' / 'places'");
    }
    if (step->duration < 0.0) {
        return fail("place_back 'duration' must be non-negative");
    }
    if (step->places.empty()) {
        return fail("place_back requires a non-empty 'places' mapping");
    }
    for (const auto& category : step->places) {
        if (category.first.empty()) {
            return fail("place_back has an empty place category");
        }
        if (category.second.empty()) {
            return fail("place_back places['" + category.first + "'] must not be empty");
        }
        for (std::size_t i = 0; i < category.second.size(); ++i) {
            const PlacePose& pose = category.second[i];
            if (pose.above.size() != config_.joint_count) {
                return fail(
                    "place_back places['" + category.first + "'][" + std::to_string(i) + "] needs "
                    + std::to_string(config_.joint_count) + " joint values, got "
                    + std::to_string(pose.above.size()));
            }
            for (const double value : pose.above) {
                if (!std::isfinite(value)) {
                    return fail(
                        "place_back places['" + category.first + "'][" + std::to_string(i)
                        + "] contains a non-finite joint value");
                }
            }
            if (!std::isfinite(pose.descend) || pose.descend < 0.0) {
                return fail(
                    "place_back places['" + category.first + "'][" + std::to_string(i)
                    + "].descend must be a finite non-negative number");
            }
        }
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kBoxTolerance;
    }
    return true;
}

StepResult PlaceBackHandler::run(const Step& step) {
    std::string category;
    if (!context_.get_string(task_blackboard_keys::kHandoverCategory, &category) || category.empty()) {
        return StepResult::failure(
            "place_back: no current block category in shared data; run handover_select first");
    }

    const char* done_key = nullptr;
    if (category == "big") {
        done_key = task_blackboard_keys::kHandoverBigDone;
    } else if (category == "sky") {
        done_key = task_blackboard_keys::kHandoverSkyDone;
    } else {
        return StepResult::failure("place_back: unsupported block category '" + category + "'");
    }

    const auto places_it = step.places.find(category);
    if (places_it == step.places.end()) {
        return StepResult::failure("place_back: no places configured for category '" + category + "'");
    }
    const int done = context_.get_int(done_key, 0);
    if (done < 0 || static_cast<std::size_t>(done) >= places_it->second.size()) {
        return StepResult::failure(
            "place_back: category '" + category + "' has no place pose for layer " + std::to_string(done + 1));
    }

    const auto ready_it = context_.task_targets().points.find("ready");
    if (ready_it == context_.task_targets().points.end()) {
        return StepResult::failure("place_back: task YAML is missing point 'ready'");
    }

    const PlacePose& pose = places_it->second[static_cast<std::size_t>(done)];
    const double joint_duration = step.duration > 0.0 ? step.duration : kApproachDuration;
    const double tolerance      = step.tolerance > 0.0 ? step.tolerance : step_defaults::kBoxTolerance;

    Step joint_step;
    joint_step.type      = "joint_move";
    joint_step.duration  = joint_duration;
    joint_step.tolerance = tolerance;
    joint_step.target    = pose.above;

    RCLCPP_INFO(
        logger_, "place_back: category '%s' layer %d (descend %.3f m), moving to above point in %.2f s",
        category.c_str(), done + 1, pose.descend, joint_duration);
    const StepResult approach = joint_motion_.run_joint_move(joint_step);
    if (!approach.ok) {
        return StepResult::failure("place_back approach: " + approach.message);
    }
    clock_.sleep_with_spin(0.5);

    if (pose.descend > 0.0) {
        Step descend_step;
        descend_step.type      = "cart_move";
        descend_step.duration  = kDescendDuration;
        descend_step.tolerance = 0.02;
        descend_step.offset    = {0.0, 0.0, -pose.descend};
        const StepResult descend = cart_motion_.run_task_space_move(descend_step, "cart_traj");
        if (!descend.ok) {
            return StepResult::failure("place_back descend: " + descend.message);
        }
    }
    clock_.sleep_with_spin(1.0);

    Step release_step;
    release_step.type   = "tool";
    release_step.action = config_.tool.off;
    std::string tool_error;
    if (!tool_.validate(&release_step, &tool_error)) {
        return StepResult::failure("place_back release: " + tool_error);
    }
    const StepResult release = tool_.run(release_step);
    if (!release.ok) {
        return StepResult::failure("place_back release: " + release.message);
    }
    clock_.sleep_with_spin(1.0);

    joint_step.duration  = kRetractDuration;
    joint_step.tolerance = step_defaults::kBoxTolerance;
    joint_step.target    = pose.above;
    const StepResult retract = joint_motion_.run_joint_move(joint_step);
    if (!retract.ok) {
        return StepResult::failure("place_back retract: " + retract.message);
    }

    Step ready_step;
    ready_step.type      = "joint_move";
    ready_step.duration  = kReadyDuration;
    ready_step.tolerance = step_defaults::kBoxTolerance;
    ready_step.target    = ready_it->second;
    const StepResult ready = joint_motion_.run_joint_move(ready_step);
    if (!ready.ok) {
        return StepResult::failure("place_back ready: " + ready.message);
    }

    context_.set_int(done_key, done + 1);
    RCLCPP_INFO(logger_, "place_back: finished category '%s' layer %d", category.c_str(), done + 1);
    return StepResult::success();
}