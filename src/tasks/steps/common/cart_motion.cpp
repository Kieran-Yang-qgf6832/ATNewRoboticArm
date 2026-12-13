#include "steps/common/cart_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>

#include "modules/verify/motion_verifier.hpp"

namespace {

struct CartesianDeviation {
    double residual{0.0};
    double commanded{0.0};
    double moved{0.0};
};

CartesianDeviation cartesian_deviation(const std::vector<double>& start, const std::vector<double>& target,
                                       const std::vector<double>& actual) {
    CartesianDeviation result;
    result.residual = MotionVerifier::max_axis_position_error(target, actual);
    for (std::size_t i = 0; i < 3; ++i) {
        result.commanded = std::max(result.commanded, std::abs(target[i] - start[i]));
        result.moved     = std::max(result.moved, std::abs(actual[i] - start[i]));
    }
    return result;
}

} // namespace

CartMotion::CartMotion(IFrameProvider& frames, ITrajectorySink& trajectory, StateWaiter& states, ITaskClock& clock,
                       CartesianReference& reference, rclcpp::Logger logger)
    : frames_(frames)
    , trajectory_(trajectory)
    , states_(states)
    , clock_(clock)
    , reference_(reference)
    , logger_(logger) {}

StepResult CartMotion::run_task_space_move(const Step& step, const std::string& state_name) {
    const StepResult entered = states_.switch_and_wait(state_name);
    if (!entered.ok) {
        return entered;
    }

    std::vector<double> start_pose;
    if (!frames_.end_effector_pose(&start_pose)) {
        return StepResult::failure(
            "cannot read the end-effector pose before publishing the task space trajectory (TF unavailable)");
    }

    std::vector<double> target_pose = start_pose;
    for (std::size_t i = 0; i < step.offset.size() && i < target_pose.size(); ++i) {
        target_pose[i] += step.offset[i];
    }

    const std::vector<std::vector<float>> points{to_float(start_pose), to_float(target_pose)};
    const std::vector<float> seconds{0.0f, static_cast<float>(step.duration)};
    const bool published = (state_name == "admittance") ? trajectory_.publish_admittance(points, seconds)
                                                        : trajectory_.publish_cart_traj(points, seconds);
    if (!published) {
        return StepResult::failure("failed to publish the task space trajectory");
    }
    RCLCPP_INFO(logger_, "%s: start [%.3f %.3f %.3f], target [%.3f %.3f %.3f], moving in %.2f s",
                state_name.c_str(), start_pose[0], start_pose[1], start_pose[2], target_pose[0], target_pose[1],
                target_pose[2], step.duration);

    clock_.sleep_with_spin(step.duration);

    const std::string state = states_.current_state(2.0);
    if (state != state_name) {
        return StepResult::failure(
            "arm_controller left " + state_name + " (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); check the controller log - an unreachable Cartesian target is rejected before any motion");
    }

    std::vector<double> current_pose;
    if (reference_.resolve(&start_pose, &target_pose, &current_pose)) {
        const CartesianDeviation deviation = cartesian_deviation(start_pose, target_pose, current_pose);
        bool off_target = false;
        if (!motion_looks_executed(deviation.residual, deviation.commanded, deviation.moved, step.tolerance,
                                   &off_target)) {
            return StepResult::failure(
                "task space trajectory appears to have been ignored: moved " + std::to_string(deviation.moved)
                + " m of the commanded " + std::to_string(deviation.commanded) + " m");
        }
        if (off_target) {
            RCLCPP_WARN(logger_, "%s finished with a residual position error of %.4f m (tolerance %.4f m)",
                        state_name.c_str(), deviation.residual, step.tolerance);
        } else {
            RCLCPP_INFO(logger_, "%s finished, position error %.4f m", state_name.c_str(), deviation.residual);
        }
    }
    return StepResult::success();
}

StepResult CartMotion::run_cart_waypoints(const Step& step) {
    const std::string state_name = "cart_traj";
    const StepResult entered    = states_.switch_and_wait(state_name);
    if (!entered.ok) {
        return entered;
    }

    std::vector<double> start_pose;
    if (!frames_.end_effector_pose(&start_pose)) {
        return StepResult::failure(
            "cannot read the end-effector pose before publishing the Cartesian waypoint trajectory "
            "(TF unavailable)");
    }
    const std::vector<double>& last = step.waypoints.back();

    const double total_duration = step.duration > 0.0 ? step.duration : 0.0;
    trajectory_.clear_waypoint_duration();
    if (!trajectory_.publish_cart_waypoints(step.waypoints, total_duration)) {
        return StepResult::failure("failed to publish the Cartesian waypoint trajectory");
    }

    double planned = 0.0;
    if (!trajectory_.wait_for_waypoint_duration(5.0, &planned) || !(planned > 0.0)) {
        return StepResult::failure(
            "arm_controller rejected the Cartesian waypoint trajectory (no planning duration within 5 s); "
            "see the controller log (inverse kinematics / joint limits / total duration)");
    }
    RCLCPP_INFO(logger_,
                "cart_waypoints: %zu waypoint(s) published, start [%.3f %.3f %.3f], last [%.3f %.3f %.3f], "
                "controller planned %.2f s (%s)",
                step.waypoints.size(), start_pose[0], start_pose[1], start_pose[2], last[0], last[1], last[2],
                planned, total_duration > 0.0 ? "user duration" : "auto");

    clock_.sleep_with_spin(planned);

    const std::string state = states_.current_state(2.0);
    if (state != state_name) {
        return StepResult::failure(
            "arm_controller left " + state_name + " (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); see the controller log (inverse kinematics / joint limits / total duration)");
    }

    std::vector<double> waypoint_target(6, 0.0);
    for (std::size_t i = 0; i < 3; ++i) {
        waypoint_target[i] = last[i];
    }
    std::vector<double> current_pose;
    if (reference_.resolve(&start_pose, &waypoint_target, &current_pose)) {
        const CartesianDeviation deviation = cartesian_deviation(start_pose, waypoint_target, current_pose);
        bool off_target = false;
        if (!motion_looks_executed(deviation.residual, deviation.commanded, deviation.moved, step.tolerance,
                                   &off_target)) {
            return StepResult::failure(
                "Cartesian waypoint trajectory appears to have been ignored: moved " + std::to_string(deviation.moved)
                + " m of the commanded " + std::to_string(deviation.commanded) + " m");
        }
        if (off_target) {
            if (deviation.commanded > step.tolerance) {
                return StepResult::failure(
                    "cart_waypoints finished " + std::to_string(deviation.residual)
                    + " m away from the last waypoint (tolerance " + std::to_string(step.tolerance) + " m)");
            }
            RCLCPP_WARN(logger_,
                        "cart_waypoints: %zu waypoint(s), planned %.2f s, final position residual %.4f m "
                        "(tolerance %.4f m)",
                        step.waypoints.size(), planned, deviation.residual, step.tolerance);
        } else {
            RCLCPP_INFO(logger_, "cart_waypoints: %zu waypoint(s), planned %.2f s, position residual %.4f m",
                        step.waypoints.size(), planned, deviation.residual);
        }
    }
    return StepResult::success();
}