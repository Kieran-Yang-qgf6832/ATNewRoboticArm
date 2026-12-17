#include "steps/vision/vision_handler.hpp"

#include <string>
#include <utility>

#include <rclcpp/logging.hpp>

#include "task_manager/step_fields.hpp"

namespace {

constexpr int kRequiredFrames = 3;
constexpr double kDefaultTimeoutS = 5.0;

bool is_start_or_switch(const std::string& action) {
    return action == "start" || action == "switch";
}

bool is_control_mode(const std::string& mode) {
    return mode == "ground" || mode == "big_top" || mode == "all";
}

}  // namespace

VisionHandler::VisionHandler(ITargetFaceProvider& targets, ITaskClock& clock,
                             IDetectionModeClient& mode_client, BoxTargetStore& target_store,
                             rclcpp::Logger logger, std::string ground_frame,
                             std::string big_top_frame, std::string big_frame)
    : targets_(targets)
    , clock_(clock)
    , mode_client_(mode_client)
    , target_store_(target_store)
    , logger_(logger)
    , ground_frame_(std::move(ground_frame))
    , big_top_frame_(std::move(big_top_frame))
    , big_frame_(std::move(big_frame)) {}

const StepDescriptor& VisionHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "vision", false, false, nullptr, 0.0, {"action", "mode", "timeout"}};
    return kDescriptor;
}

bool VisionHandler::validate(Step* step, std::string* error) const {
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
    if (usage.to || usage.target || usage.orientation || usage.position || usage.max_drift || usage.ui
        || usage.waypoints || usage.offset || usage.tool_offset || usage.use_cached_snapshot
        || usage.places || usage.payloads || usage.frame) {
        return fail("vision accepts only 'action' / 'mode' / 'timeout'");
    }
    if (step->action.empty()) {
        return fail("vision requires an 'action' (start / switch / stop)");
    }
    if (!is_start_or_switch(step->action) && step->action != "stop") {
        return fail("vision 'action' must be start / switch / stop, got '" + step->action + "'");
    }
    if (step->action == "stop") {
        if (!step->mode.empty() && step->mode != "idle") {
            return fail("vision action 'stop' implies mode 'idle' and does not accept mode '" + step->mode + "'");
        }
        return true;
    }
    if (!is_control_mode(step->mode)) {
        return fail("vision action '" + step->action + "' requires mode ground / big_top / all, got '"
                    + step->mode + "'");
    }
    return true;
}

std::string VisionHandler::target_frame_for_mode(const std::string& mode) const {
    if (mode == "ground") {
        return ground_frame_;
    }
    if (mode == "big_top") {
        return big_top_frame_;
    }
    return big_frame_;
}

bool VisionHandler::wait_for_consecutive_targets(const std::string& frame, double timeout_s,
                                                 int required_frames, std::string* error) {
    const double deadline = clock_.monotonic_seconds() + timeout_s;
    robot_msgs::msg::TargetFace target;
    int consecutive = 0;
    rclcpp::Time last_stamp(0, 0, RCL_ROS_TIME);
    bool have_stamp = false;
    std::string last_reason = "no TargetFace message received yet";

    while (clock_.ros_ok()) {
        if (targets_.latest_target_face(frame, &target)) {
            if (!target.valid) {
                last_reason = "TargetFace.valid=false";
            } else if (target.child_frame_id != frame) {
                last_reason = "TargetFace.child_frame_id='" + target.child_frame_id + "' != '" + frame + "'";
            } else {
                const rclcpp::Time stamp(target.header.stamp);
                if (!have_stamp || stamp != last_stamp) {
                    last_stamp = stamp;
                    have_stamp = true;
                    ++consecutive;
                    if (consecutive >= required_frames) {
                        return true;
                    }
                }
                last_reason = "waiting consecutive valid frames " + std::to_string(consecutive) + "/"
                              + std::to_string(required_frames);
            }
        }
        if (clock_.monotonic_seconds() >= deadline) {
            break;
        }
        clock_.sleep_with_spin(0.02);
    }

    if (error != nullptr) {
        *error = "no " + std::to_string(required_frames) + " consecutive valid targets in frame '" + frame
                 + "' within " + std::to_string(timeout_s) + " s (last state: " + last_reason + ")";
    }
    return false;
}

StepResult VisionHandler::run(const Step& step) {
    std::string error;
    if (step.action == "stop") {
        if (!mode_client_.set_detection_mode("idle", &error)) {
            return StepResult::failure("vision: " + error);
        }
        target_store_.clear();
        RCLCPP_INFO(logger_, "vision: detection mode -> idle; cleared cached target snapshot");
        return StepResult::success();
    }

    if (!mode_client_.set_detection_mode(step.mode, &error)) {
        return StepResult::failure("vision: " + error);
    }
    const std::string frame = target_frame_for_mode(step.mode);
    const double timeout_s = step.timeout > 0.0 ? step.timeout : kDefaultTimeoutS;
    if (!wait_for_consecutive_targets(frame, timeout_s, kRequiredFrames, &error)) {
        return StepResult::failure("vision: " + error);
    }
    RCLCPP_INFO(logger_, "vision: action=%s mode=%s; frame '%s' consecutive %d frames valid",
                step.action.c_str(), step.mode.c_str(), frame.c_str(), kRequiredFrames);
    return StepResult::success();
}