#include "steps/box_look/box_look_handler.hpp"

#include <cmath>
#include <string>

#include <rclcpp/logging.hpp>

#include "task_manager/step_fields.hpp"
#include "context/task_blackboard_keys.hpp"

BoxLookHandler::BoxLookHandler(BoxTargetResolver& target_resolver, BoxTargetStore& target_store,
                               const TaskConfig& config, TaskContext& context, rclcpp::Logger logger)
    : target_resolver_(target_resolver)
    , target_store_(target_store)
    , config_(config)
    , context_(context)
    , logger_(logger) {}

const StepDescriptor& BoxLookHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "box_look", false, false, nullptr, 0.0, {"duration", "tolerance", "frame"}};
    return kDescriptor;
}

bool BoxLookHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.action || usage.mode || usage.timeout || usage.orientation
        || usage.position || usage.max_drift
        || usage.ui || usage.waypoints || usage.offset || usage.tool_offset || usage.use_cached_snapshot
        || usage.places || usage.payloads) {
        return fail("box_look accepts only 'duration' / 'tolerance' / 'frame'");
    }
    if (step->frame.empty()) {
        step->frame = config_.box_move.frame;
    }
    return true;
}

StepResult BoxLookHandler::run(const Step& step) {
    BoxTargetSnapshot snapshot;
    std::vector<std::string> terminal_issues;
    std::string error;
    if (!target_resolver_.acquire(step.frame, &snapshot, &error, &terminal_issues)) {
        for (const std::string& issue : terminal_issues) {
            if (issue == "stack-overflow") {
                return StepResult::failure("box_look: " + error);
            }
        }
        for (const std::string& issue : terminal_issues) {
            if (issue == "stack-full") {
                context_.set_bool(task_blackboard_keys::kStackFull, true);
                RCLCPP_INFO(logger_, "box_look: stack-full; stacking loop will stop");
                return StepResult::success();
            }
        }
        return StepResult::failure("box_look: " + error);
    }
    target_store_.store(snapshot);
    RCLCPP_INFO(
        logger_,
        "box_look: cached frame '%s' (age %.3f s, layer %d), face [%.3f %.3f %.3f], quaternion [%.3f %.3f %.3f %.3f]",
        snapshot.frame.c_str(), snapshot.age, snapshot.layer_key, snapshot.face_position[0],
        snapshot.face_position[1], snapshot.face_position[2], snapshot.face_quaternion[0],
        snapshot.face_quaternion[1], snapshot.face_quaternion[2], snapshot.face_quaternion[3]);
    return StepResult::success();
}