#include "position_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>
#include <robot_msgs/msg/cart_traj_cmd.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include "motion_math.hpp"

namespace {

constexpr int kBoxMoveOrientationSegments = 6;

} // namespace

PositionMotion::PositionMotion(IFrameProvider& frames, ITrajectorySink& trajectory, StateWaiter& states,
                               ITaskClock& clock, CartesianReference& reference, rclcpp::Logger logger,
                               PositionMotionConfig config, std::function<void(const std::string&)> status_sink)
    : frames_(frames)
    , trajectory_(trajectory)
    , states_(states)
    , clock_(clock)
    , reference_(reference)
    , logger_(logger)
    , config_(config)
    , status_sink_(std::move(status_sink)) {}

StepResult PositionMotion::run_position_move(const Step& step, const PositionMoveOptions& options) {
    const std::string state_name = "cart_traj";
    const StepResult entered     = states_.switch_and_wait(state_name);
    if (!entered.ok) {
        return entered;
    }

    std::vector<double> start_pose;
    if (!frames_.end_effector_pose(&start_pose)) {
        return StepResult::failure(
            "cannot read the end-effector pose before publishing the position-constrained trajectory "
            "(TF unavailable)");
    }
    std::vector<double> start_quaternion;
    if (!frames_.end_effector_quaternion(&start_quaternion)) {
        return StepResult::failure(
            "cannot read the end-effector orientation before the position-constrained trajectory "
            "(TF unavailable)");
    }

    const bool constrain_tool_axis = !step.orientation.empty();

    std::vector<double> target_pose = start_pose;
    for (std::size_t i = 0; i < 3; ++i) {
        target_pose[i] = step.position[i];
    }

    tf2::Vector3 target_axis(0.0, 0.0, 1.0);
    if (constrain_tool_axis) {
        const std::vector<double> target_rotation =
            motion_math::build_tool_axis_target(start_quaternion, step.orientation, config_.tool_axis);
        if (target_rotation.size() != 3) {
            return StepResult::failure("internal error: failed to build the tool-axis target orientation");
        }
        for (std::size_t i = 0; i < 3; ++i) {
            target_pose[3 + i] = target_rotation[i];
        }

        tf2::Quaternion q_given(step.orientation[0], step.orientation[1], step.orientation[2], step.orientation[3]);
        q_given.normalize();
        target_axis = motion_math::tool_axis_from_quaternion(q_given, config_.tool_axis);
    }

    const auto mode = constrain_tool_axis ? robot_msgs::msg::CartTrajCmd::MODE_POSITION_AND_TOOL_AXIS
                                          : robot_msgs::msg::CartTrajCmd::MODE_POSITION_ONLY;

    std::vector<std::vector<float>> points;
    std::vector<float> seconds;
    if (constrain_tool_axis && step.type == "box_move" && step.duration > 0.0) {
        tf2::Quaternion q_start(start_quaternion[0], start_quaternion[1], start_quaternion[2], start_quaternion[3]);
        q_start.normalize();
        tf2::Quaternion q_target =
            motion_math::quaternion_from_rotation_vector({target_pose[3], target_pose[4], target_pose[5]});
        if (q_start.dot(q_target) < 0.0) {
            q_target = tf2::Quaternion(-q_target.x(), -q_target.y(), -q_target.z(), -q_target.w());
        }
        q_target.normalize();

        std::vector<double> previous_rotation{start_pose[3], start_pose[4], start_pose[5]};
        points.reserve(static_cast<std::size_t>(kBoxMoveOrientationSegments) + 1);
        seconds.reserve(static_cast<std::size_t>(kBoxMoveOrientationSegments) + 1);
        points.push_back(to_float(start_pose));
        seconds.push_back(0.0f);
        for (int segment = 1; segment < kBoxMoveOrientationSegments; ++segment) {
            const double s = static_cast<double>(segment) / static_cast<double>(kBoxMoveOrientationSegments);
            std::vector<double> point = start_pose;
            for (std::size_t i = 0; i < 3; ++i) {
                point[i] = start_pose[i] + s * (target_pose[i] - start_pose[i]);
            }
            tf2::Quaternion q_segment = q_start.slerp(q_target, s);
            q_segment.normalize();
            std::vector<double> rotation = motion_math::quaternion_to_rotation_vector(q_segment);
            rotation = motion_math::rotation_vector_near_reference(rotation, previous_rotation);
            for (std::size_t i = 0; i < 3; ++i) {
                point[3 + i] = rotation[i];
            }
            previous_rotation = rotation;
            points.push_back(to_float(point));
            seconds.push_back(static_cast<float>(s * step.duration));
        }
        std::vector<double> final_rotation{target_pose[3], target_pose[4], target_pose[5]};
        final_rotation = motion_math::rotation_vector_near_reference(final_rotation, previous_rotation);
        for (std::size_t i = 0; i < 3; ++i) {
            target_pose[3 + i] = final_rotation[i];
        }
        points.push_back(to_float(target_pose));
        seconds.push_back(static_cast<float>(step.duration));
    } else {
        points = {to_float(start_pose), to_float(target_pose)};
        seconds = {0.0f, static_cast<float>(step.duration)};
    }

    if (!trajectory_.publish_cart_traj(points, seconds, mode, options.position_pass_tolerance)) {
        return StepResult::failure("failed to publish the position-constrained trajectory");
    }

    if (constrain_tool_axis) {
        tf2::Quaternion q_start(start_quaternion[0], start_quaternion[1], start_quaternion[2], start_quaternion[3]);
        q_start.normalize();
        const tf2::Vector3 start_axis = motion_math::tool_axis_from_quaternion(q_start, config_.tool_axis);
        const double axis_change_deg =
            std::acos(std::clamp(start_axis.dot(target_axis), -1.0, 1.0)) / motion_math::kDegToRad;
        RCLCPP_INFO(logger_,
                    "%s: start [%.3f %.3f %.3f], target [%.3f %.3f %.3f], tool axis [%.3f %.3f %.3f] -> "
                    "[%.3f %.3f %.3f] (%.2f deg), moving in %.2f s (may stop up to %.3f m short)",
                    step.type.c_str(), start_pose[0], start_pose[1], start_pose[2], target_pose[0], target_pose[1],
                    target_pose[2], start_axis.x(), start_axis.y(), start_axis.z(), target_axis.x(), target_axis.y(),
                    target_axis.z(), axis_change_deg, step.duration, options.position_pass_tolerance);
    } else {
        RCLCPP_INFO(logger_,
                    "%s: start [%.3f %.3f %.3f], target [%.3f %.3f %.3f], moving in %.2f s "
                    "(orientation unconstrained, may stop up to %.3f m short)",
                    step.type.c_str(), start_pose[0], start_pose[1], start_pose[2], target_pose[0], target_pose[1],
                    target_pose[2], step.duration, options.position_pass_tolerance);
    }

    {
        const double deadline = clock_.monotonic_seconds() + step.duration;
        while (clock_.ros_ok() && clock_.monotonic_seconds() < deadline) {
            states_.hold(0.05);
            const std::string state_now = states_.current_state(0.5);
            if (!state_now.empty() && state_now != state_name) {
                break;
            }
        }
    }

    const std::string state = states_.current_state(2.0);
    if (state != state_name) {
        double moved_m   = 0.0;
        double angle_deg = 180.0;
        std::vector<double> pose_after_failure;
        std::vector<double> quaternion_after_failure;
        if (frames_.end_effector_pose(&pose_after_failure)) {
            for (std::size_t i = 0; i < 3; ++i) {
                moved_m = std::max(moved_m, std::abs(pose_after_failure[i] - start_pose[i]));
            }
        }
        if (frames_.end_effector_quaternion(&quaternion_after_failure)) {
            angle_deg = motion_math::quaternion_angle_deg(start_quaternion, quaternion_after_failure);
        }
        const bool no_motion = moved_m < 0.005 && angle_deg < 1.0;
        return StepResult::failure(
            "arm_controller left " + state_name + " (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "') after moving " + format_number(moved_m, 4) + " m / " + format_number(angle_deg, 2) + " deg; "
            + (no_motion ? "treated as a pre-check rejection before motion (target exceeds the "
                               + format_number(options.position_pass_tolerance, 3) + " m / "
                               + format_number(config_.axis_tolerance_deg, 2)
                               + " deg allowance; see the controller log)"
                         : "motion had already started, no automatic fallback"));
    }

    std::vector<double> current_pose;
    if (!reference_.resolve(&start_pose, &target_pose, &current_pose)) {
        if (options.strict_position) {
            return StepResult::failure("cannot verify the final position after the motion (TF unavailable)");
        }
    } else {
        double residual  = 0.0;
        double commanded = 0.0;
        double moved     = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            residual  = std::max(residual, std::abs(current_pose[i] - target_pose[i]));
            commanded = std::max(commanded, std::abs(target_pose[i] - start_pose[i]));
            moved     = std::max(moved, std::abs(current_pose[i] - start_pose[i]));
        }
        bool off_target = false;
        if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
            return StepResult::failure(
                "position-constrained trajectory appears to have been ignored: moved " + std::to_string(moved)
                + " m of the commanded " + std::to_string(commanded) + " m");
        }
        if (off_target) {
            if (options.strict_position) {
                return StepResult::failure(
                    step.type + " finished with a residual position error of " + format_number(residual, 4)
                    + " m (tolerance " + format_number(step.tolerance, 4) + " m)");
            }
            RCLCPP_WARN(logger_, "%s finished with a residual position error of %.4f m (tolerance %.4f m)",
                        step.type.c_str(), residual, step.tolerance);
        } else {
            RCLCPP_INFO(logger_, "%s finished, position error %.4f m", step.type.c_str(), residual);
        }
    }

    if (constrain_tool_axis) {
        std::vector<double> current_quaternion;
        if (!frames_.end_effector_quaternion(&current_quaternion)) {
            return StepResult::failure("cannot verify the tool-axis constraint after the motion (TF unavailable)");
        }
        tf2::Quaternion q_current(current_quaternion[0], current_quaternion[1], current_quaternion[2],
                                  current_quaternion[3]);
        q_current.normalize();
        const tf2::Vector3 current_axis =
            motion_math::tool_axis_from_quaternion(q_current, config_.tool_axis);
        const double error_deg =
            std::acos(std::clamp(current_axis.dot(target_axis), -1.0, 1.0)) / motion_math::kDegToRad;
        if (error_deg > config_.axis_tolerance_deg) {
            return StepResult::failure(
                step.type + " tool-axis error " + format_number(error_deg, 2) + " deg exceeds "
                + format_number(config_.axis_tolerance_deg, 2) + " deg");
        }
        if (step.type == "box_move") {
            const double tip_offset_mm =
                2.0 * step.tool_offset * std::sin(0.5 * error_deg * motion_math::kDegToRad) * 1000.0;
            RCLCPP_INFO(logger_,
                        "%s finished, tool-axis error %.2f deg (tolerance %.2f deg; roll about z is free), "
                        "tool-tip offset %.2f mm (read-only, not a criterion)",
                        step.type.c_str(), error_deg, config_.axis_tolerance_deg, tip_offset_mm);
        } else {
            RCLCPP_INFO(logger_,
                        "%s finished, tool-axis error %.2f deg (tolerance %.2f deg; roll about z is free)",
                        step.type.c_str(), error_deg, config_.axis_tolerance_deg);
        }
        return StepResult::success();
    }

    std::vector<double> current_quaternion;
    if (frames_.end_effector_quaternion(&current_quaternion)) {
        const double drift_deg = motion_math::quaternion_angle_deg(start_quaternion, current_quaternion);
        if (drift_deg > step.max_drift_deg) {
            const std::string message = step.type + " orientation drift " + format_number(drift_deg, 2)
                                        + " deg exceeds " + format_number(step.max_drift_deg, 2) + " deg";
            RCLCPP_WARN(logger_, "%s (warning only; orientation is unconstrained)", message.c_str());
            if (status_sink_) {
                status_sink_("sequence:warning: " + message);
            }
        } else {
            RCLCPP_INFO(logger_, "%s orientation drift %.2f deg (warn threshold %.2f deg)", step.type.c_str(),
                        drift_deg, step.max_drift_deg);
        }
    }
    return StepResult::success();
}