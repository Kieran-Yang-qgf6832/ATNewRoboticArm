#include "steps/common/joint_motion.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>

#include "modules/verify/motion_verifier.hpp"

namespace {

struct JointDeviation {
    double residual{0.0};
    double commanded{0.0};
    double moved{0.0};
};

JointDeviation joint_deviation(const std::vector<double>& start, const std::vector<double>& target,
                               const std::vector<double>& settled) {
    JointDeviation result;
    result.residual = MotionVerifier::max_joint_error(target, settled);
    for (std::size_t i = 0; i < settled.size(); ++i) {
        result.commanded = std::max(result.commanded, std::abs(target[i] - start[i]));
        result.moved     = std::max(result.moved, std::abs(settled[i] - start[i]));
    }
    return result;
}

} // namespace

JointMotion::JointMotion(IJointStateProvider& joints, ITrajectorySink& trajectory, StateWaiter& states,
                         ITaskClock& clock, rclcpp::Logger logger)
    : joints_(joints)
    , trajectory_(trajectory)
    , states_(states)
    , clock_(clock)
    , logger_(logger) {}

StepResult JointMotion::ensure_joint_traj() {
    if (states_.current_state(2.0) == "joint_traj") {
        return StepResult::success();
    }
    return states_.switch_and_wait("joint_traj");
}

StepResult JointMotion::run_joint_move(const Step& step) {
    const StepResult entered = states_.switch_and_wait("joint_traj");
    if (!entered.ok) {
        return entered;
    }

    if (!joints_.have_joint_states()) {
        return StepResult::failure("no valid /joint_states before publishing the joint trajectory");
    }
    const std::vector<double> start = joints_.joint_positions();
    if (start.size() != step.target.size()) {
        return StepResult::failure("joint state size does not match the target size");
    }

    const std::vector<std::vector<float>> points{to_float(start), to_float(step.target)};
    const std::vector<float> seconds{0.0f, static_cast<float>(step.duration)};
    if (!trajectory_.publish_joint_traj(points, seconds)) {
        return StepResult::failure("failed to publish the joint trajectory");
    }
    RCLCPP_INFO(logger_, "joint trajectory published, moving in %.2f s", step.duration);

    clock_.sleep_with_spin(step.duration);

    const std::string state = states_.current_state(2.0);
    if (state != "joint_traj") {
        return StepResult::failure(
            "arm_controller left joint_traj (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); see the controller log for the failing stage (inverse kinematics / inverse dynamics)");
    }

    if (joints_.have_joint_states() && joints_.joint_positions().size() == step.target.size()) {
        const JointDeviation deviation = joint_deviation(start, step.target, joints_.joint_positions());
        bool off_target = false;
        if (!motion_looks_executed(deviation.residual, deviation.commanded, deviation.moved, step.tolerance,
                                   &off_target)) {
            return StepResult::failure(
                "joint trajectory appears to have been ignored: moved " + std::to_string(deviation.moved)
                + " rad of the commanded " + std::to_string(deviation.commanded) + " rad");
        }
        if (off_target) {
            RCLCPP_WARN(logger_, "joint trajectory finished with a residual joint error of %.4f rad (tolerance %.4f rad)",
                        deviation.residual, step.tolerance);
        } else {
            RCLCPP_INFO(logger_, "joint trajectory finished, max joint error %.4f rad", deviation.residual);
        }
    }
    return StepResult::success();
}

StepResult JointMotion::run_joint_waypoints(const Step& step) {
    const StepResult entered = states_.switch_and_wait("joint_traj");
    if (!entered.ok) {
        return entered;
    }

    if (!joints_.have_joint_states()) {
        return StepResult::failure("no valid /joint_states before publishing the joint waypoint trajectory");
    }
    const std::vector<double> start = joints_.joint_positions();
    const std::vector<double>& last = step.waypoints.back();
    if (start.size() != last.size()) {
        return StepResult::failure("joint state size does not match the waypoint size");
    }

    const double total_duration = step.duration > 0.0 ? step.duration : 0.0;
    trajectory_.clear_waypoint_duration();
    if (!trajectory_.publish_joint_waypoints(step.waypoints, total_duration)) {
        return StepResult::failure("failed to publish the joint waypoint trajectory");
    }

    double planned = 0.0;
    if (!trajectory_.wait_for_waypoint_duration(5.0, &planned) || !(planned > 0.0)) {
        return StepResult::failure(
            "arm_controller rejected the joint waypoint trajectory (no planning duration within 5 s); "
            "see the controller log (inverse kinematics / joint limits / total duration)");
    }
    RCLCPP_INFO(logger_, "joint_waypoints: %zu waypoint(s) published, controller planned %.2f s (%s)",
                step.waypoints.size(), planned, total_duration > 0.0 ? "user duration" : "auto");

    clock_.sleep_with_spin(planned);

    const std::string state = states_.current_state(2.0);
    if (state != "joint_traj") {
        return StepResult::failure(
            "arm_controller left joint_traj (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); see the controller log for the failing stage (inverse kinematics / inverse dynamics)");
    }

    if (joints_.have_joint_states() && joints_.joint_positions().size() == last.size()) {
        const JointDeviation deviation = joint_deviation(start, last, joints_.joint_positions());
        bool off_target = false;
        if (!motion_looks_executed(deviation.residual, deviation.commanded, deviation.moved, step.tolerance,
                                   &off_target)) {
            return StepResult::failure(
                "joint waypoint trajectory appears to have been ignored: moved " + std::to_string(deviation.moved)
                + " rad of the commanded " + std::to_string(deviation.commanded) + " rad");
        }
        if (off_target) {
            if (deviation.commanded > step.tolerance) {
                return StepResult::failure(
                    "joint_waypoints finished " + std::to_string(deviation.residual)
                    + " rad away from the last waypoint (tolerance " + std::to_string(step.tolerance) + " rad)");
            }
            RCLCPP_WARN(logger_,
                        "joint_waypoints: %zu waypoint(s), planned %.2f s, final joint residual %.4f rad "
                        "(tolerance %.4f rad)",
                        step.waypoints.size(), planned, deviation.residual, step.tolerance);
        } else {
            RCLCPP_INFO(logger_, "joint_waypoints: %zu waypoint(s), planned %.2f s, max joint residual %.4f rad",
                        step.waypoints.size(), planned, deviation.residual);
        }
    }
    return StepResult::success();
}