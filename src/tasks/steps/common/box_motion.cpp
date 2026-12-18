#include "steps/common/box_motion.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include "modules/box_orientation.hpp"
#include "modules/motion_math.hpp"

BoxMotion::BoxMotion(ITargetFaceProvider& targets, IFrameProvider& frames, PositionMotion& position,
                     ITaskClock& clock, rclcpp::Clock::SharedPtr ros_clock, rclcpp::Logger logger,
                     BoxMotionConfig config, BoxTargetStore* target_store)
    : targets_(targets)
    , frames_(frames)
    , position_(position)
    , clock_(clock)
    , ros_clock_(std::move(ros_clock))
    , logger_(logger)
    , config_(std::move(config))
    , resolver_(std::make_unique<BoxTargetResolver>(
          targets_, frames_, clock_, ros_clock_, logger_,
          BoxTargetConfig{config_.max_age, config_.target_timeout, config_.require_fresh_stamp}))
    , target_store_(target_store) {}

StepResult BoxMotion::run_box_move(const Step& step) {
    const std::string frame  = step.frame;
    const double tool_offset = step.tool_offset;

    BoxTargetSnapshot snapshot;
    BoxTargetSnapshot previous;
    const bool had_previous = target_store_ != nullptr && target_store_->peek(&previous);
    if (step.use_cached_snapshot) {
        if (target_store_ == nullptr || !target_store_->peek(&snapshot)) {
            return StepResult::failure("box_move: no cached target snapshot for use_cached_snapshot");
        }
    } else if (target_store_ == nullptr || !target_store_->load_fresh(config_.max_age, ros_clock_, &snapshot)) {
        std::string acquire_error;
        if (!resolver_->acquire(frame, &snapshot, &acquire_error)) {
            return StepResult::failure("box_move: " + acquire_error);
        }
        if (had_previous) {
            const double drift = BoxTargetStore::position_distance(previous, snapshot);
            if (drift > config_.snapshot_drift_tolerance) {
                return StepResult::failure(
                    "box_move: target moved " + format_number(drift, 4) + " m since box_pregrasp (tolerance "
                    + format_number(config_.snapshot_drift_tolerance, 4)
                    + " m); refusing to approach a stale target");
            }
        }
    }

    BoxGoal goal;
    std::string goal_error;
    if (!resolver_->resolve_goal(snapshot, tool_offset, step.offset, step.orientation, config_.box_move_tool_axis,
                                 config_.tool_axis, &goal, &goal_error)) {
        return StepResult::failure("box_move: " + goal_error);
    }

    const double target_age              = snapshot.age;
    const std::vector<double>& face_pose = snapshot.face_position;
    const tf2::Vector3 normal_base(goal.normal[0], goal.normal[1], goal.normal[2]);
    const tf2::Vector3 face_z = -normal_base;

    Step resolved     = step;
    resolved.type     = "box_move";
    resolved.position = goal.position;
    resolved.orientation.clear();
    if (!goal.orientation.empty()) {
        resolved.orientation = goal.orientation;
    }
    resolved.max_drift_deg = 0.0;

    RCLCPP_INFO(logger_,
                "box_move: frame '%s', target age %.3f s, face [%.3f %.3f %.3f], face normal(base_link) "
                "[%.3f %.3f %.3f], tool_offset %.3f m, target offset [%.3f %.3f %.3f], link6 target "
                "[%.3f %.3f %.3f], orientation %s",
                frame.c_str(), target_age, face_pose[0], face_pose[1], face_pose[2], normal_base.x(), normal_base.y(),
                normal_base.z(), tool_offset, step.offset.empty() ? 0.0 : step.offset[0],
                step.offset.empty() ? 0.0 : step.offset[1], step.offset.empty() ? 0.0 : step.offset[2],
                resolved.position[0], resolved.position[1], resolved.position[2],
                step.orientation.empty() ? "auto (tool axis on face normal)" : "custom");

    if (!resolved.orientation.empty()) {
        tf2::Quaternion q_tool(resolved.orientation[0], resolved.orientation[1], resolved.orientation[2],
                               resolved.orientation[3]);
        q_tool.normalize();
        const tf2::Vector3 target_tool_axis =
            motion_math::tool_axis_from_quaternion(q_tool, config_.tool_axis);
        const double tool_axis_error_deg =
            std::acos(std::clamp(target_tool_axis.dot(face_z), -1.0, 1.0)) / motion_math::kDegToRad;
        RCLCPP_INFO(logger_, "box_move: tool_axis=%s target axis(base_link) [%.3f %.3f %.3f], axis error %.6f deg",
                    robot_msgs::tool_axis::name(config_.tool_axis), target_tool_axis.x(), target_tool_axis.y(),
                    target_tool_axis.z(), tool_axis_error_deg);
    }

    PositionMoveOptions options;
    options.strict_position         = true;
    options.position_pass_tolerance = step.tolerance;
    return position_.run_position_move(resolved, options);
}