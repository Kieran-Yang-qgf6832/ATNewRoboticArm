#include "box_motion.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include "box_orientation.hpp"
#include "motion_math.hpp"

BoxMotion::BoxMotion(ITargetFaceProvider& targets, IFrameProvider& frames, PositionMotion& position,
                     ITaskClock& clock, rclcpp::Clock::SharedPtr ros_clock, rclcpp::Logger logger,
                     BoxMotionConfig config)
    : targets_(targets)
    , frames_(frames)
    , position_(position)
    , clock_(clock)
    , ros_clock_(std::move(ros_clock))
    , logger_(logger)
    , config_(std::move(config)) {}

StepResult BoxMotion::run_box_move(const Step& step) {
    const std::string frame  = step.frame;
    const double tool_offset = step.tool_offset;
    const double deadline    = clock_.monotonic_seconds() + config_.target_timeout;
    robot_msgs::msg::TargetFace target;
    std::vector<double> face_pose;
    std::vector<double> face_quaternion;
    rclcpp::Time tf_stamp;
    double target_age = 0.0;
    bool have_target  = false;
    std::string last_reason = "no TargetFace message received yet";

    while (clock_.ros_ok()) {
        if (targets_.latest_target_face(frame, &target)) {
            if (!target.valid) {
                last_reason = "TargetFace.valid=false";
            } else if (target.child_frame_id != frame) {
                last_reason = "TargetFace.child_frame_id='" + target.child_frame_id + "' != '" + frame + "'";
            } else {
                const rclcpp::Time stamp(target.header.stamp, ros_clock_->get_clock_type());
                const double age = (ros_clock_->now() - stamp).seconds();
                if (std::abs(age) > config_.max_age) {
                    last_reason = "TargetFace stamp age " + format_number(age, 3) + " s exceeds max_age "
                                  + format_number(config_.max_age, 3) + " s (check use_sim_time)";
                } else if (frames_.lookup_frame_pose(frame, &face_pose, &face_quaternion, &tf_stamp)) {
                    const double tf_age = (ros_clock_->now() - tf_stamp).seconds();
                    if (std::abs(tf_age) <= config_.max_age) {
                        target_age  = age;
                        have_target = true;
                        break;
                    }
                    last_reason = "TF stamp age " + format_number(tf_age, 3) + " s exceeds max_age "
                                  + format_number(config_.max_age, 3) + " s";
                } else {
                    last_reason = "TF base_link -> " + frame + " is not available yet";
                }
            }
        }
        if (clock_.monotonic_seconds() >= deadline) {
            break;
        }
        clock_.sleep_with_spin(0.02);
    }

    if (!have_target) {
        return StepResult::failure(
            "box_move: no valid target in frame '" + frame + "' within " + format_number(config_.target_timeout, 2)
            + " s (last state: " + last_reason + "); check the detector, the frame name and use_sim_time");
    }

    tf2::Quaternion q_face(face_quaternion[0], face_quaternion[1], face_quaternion[2], face_quaternion[3]);
    q_face.normalize();
    tf2::Vector3 face_z = tf2::Matrix3x3(q_face) * tf2::Vector3(0.0, 0.0, 1.0);
    if (face_z.length() < 1e-9) {
        return StepResult::failure("box_move: target_face orientation is degenerate; cannot compute standoff");
    }
    face_z.normalize();
    const tf2::Vector3 normal_base = -face_z;

    Step resolved = step;
    resolved.type = "box_move";
    resolved.position = {
        face_pose[0] + tool_offset * normal_base.x(),
        face_pose[1] + tool_offset * normal_base.y(),
        face_pose[2] + tool_offset * normal_base.z(),
    };
    if (!step.offset.empty()) {
        resolved.position[0] += step.offset[0];
        resolved.position[1] += step.offset[1];
        resolved.position[2] += step.offset[2];
    }
    if (config_.box_move_tool_axis) {
        if (!make_box_tool_orientation(face_quaternion, config_.tool_axis, &resolved.orientation)) {
            return StepResult::failure(
                "box_move: cannot derive a tool orientation for tool_axis="
                + std::string(robot_msgs::tool_axis::name(config_.tool_axis)));
        }
    }
    resolved.max_drift_deg = 0.0;

    RCLCPP_INFO(logger_,
                "box_move: frame '%s', target age %.3f s, face [%.3f %.3f %.3f], face normal(base_link) "
                "[%.3f %.3f %.3f], tool_offset %.3f m, target offset [%.3f %.3f %.3f], link6 target "
                "[%.3f %.3f %.3f]",
                frame.c_str(), target_age, face_pose[0], face_pose[1], face_pose[2], normal_base.x(), normal_base.y(),
                normal_base.z(), tool_offset, step.offset.empty() ? 0.0 : step.offset[0],
                step.offset.empty() ? 0.0 : step.offset[1], step.offset.empty() ? 0.0 : step.offset[2],
                resolved.position[0], resolved.position[1], resolved.position[2]);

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