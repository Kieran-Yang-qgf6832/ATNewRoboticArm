#include "modules/motion_common.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <iomanip>
#include <sstream>
#include <utility>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

std::string format_number(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

std::string join_strings(const std::vector<std::string>& values) {
    std::string text;
    for (std::size_t i = 0; i < values.size(); ++i) {
        text += (i == 0 ? "" : ", ");
        text += values[i];
    }
    return text;
}

std::vector<float> to_float(const std::vector<double>& values) {
    std::vector<float> result;
    result.reserve(values.size());
    for (const double value : values) {
        result.push_back(static_cast<float>(value));
    }
    return result;
}

bool motion_looks_executed(double residual, double commanded, double moved, double tolerance, bool* off_target) {
    if (residual <= tolerance) {
        *off_target = false;
        return true;
    }
    *off_target = true;
    if (commanded <= tolerance) {
        return true;
    }
    return moved >= 0.5 * commanded;
}

StateWaiter::StateWaiter(IControllerStateClient& state, ITaskClock& clock, StateWaiterConfig config)
    : state_(state)
    , clock_(clock)
    , config_(config) {}

StepResult StateWaiter::switch_and_wait(const std::string& state) {
    const StepResult switched = set_state(state);
    if (!switched.ok) {
        return switched;
    }
    clock_.sleep_with_spin(config_.state_settle);
    return wait_for_state(state);
}

StepResult StateWaiter::wait_for_state(const std::string& expected) {
    const double deadline = clock_.monotonic_seconds() + config_.step_timeout;
    std::string state;
    while (clock_.ros_ok()) {
        state_.spin_some();
        state = state_.controller_state(0.5);
        if (state == expected) {
            return StepResult::success();
        }
        if (state == "idel") {
            return StepResult::failure("arm_controller stayed in idel instead of entering '" + expected + "'");
        }
        if (clock_.monotonic_seconds() >= deadline) {
            return StepResult::failure(
                "arm_controller did not enter '" + expected + "' within " + format_number(config_.step_timeout, 2)
                + " s (current state: " + (state.empty() ? "<unknown>" : state) + ")");
        }
        clock_.sleep_with_spin(0.05);
    }
    return StepResult::failure("interrupted while waiting for state '" + expected + "'");
}

StepResult StateWaiter::wait_for_idel(const std::string& context) {
    const double deadline = clock_.monotonic_seconds() + config_.step_timeout;
    std::string state;
    while (clock_.ros_ok()) {
        state_.spin_some();
        state = state_.controller_state(0.5);
        if (state == "idel") {
            return StepResult::success();
        }
        if (clock_.monotonic_seconds() >= deadline) {
            return StepResult::failure(
                context + " did not reach 'idel' within " + format_number(config_.step_timeout, 2)
                + " s (current state: " + (state.empty() ? "<unknown>" : state) + ")");
        }
        clock_.sleep_with_spin(0.05);
    }
    return StepResult::failure(context + " was interrupted");
}

StepResult StateWaiter::set_state(const std::string& state) {
    if (!state_.set_exp_state(state)) {
        return StepResult::failure("failed to switch arm_controller to " + state);
    }
    return StepResult::success();
}

void StateWaiter::hold(double seconds) {
    clock_.sleep_with_spin(seconds);
}

CartesianReference::CartesianReference(IFrameProvider& frames, std::string world_frame)
    : frames_(frames)
    , world_frame_(std::move(world_frame)) {}

bool CartesianReference::resolve(std::vector<double>* start, std::vector<double>* target,
                                 std::vector<double>* actual) const {
    if (start == nullptr || target == nullptr || actual == nullptr) {
        return false;
    }

    std::vector<double> anchor_position;
    std::vector<double> anchor_quaternion;
    if (!frames_.cart_traj_comp_active() || !frames_.cart_traj_anchor(&anchor_position, &anchor_quaternion)) {
        return frames_.end_effector_pose(actual);
    }

    tf2::Quaternion rotation(anchor_quaternion[0], anchor_quaternion[1], anchor_quaternion[2], anchor_quaternion[3]);
    if (rotation.length2() < 1e-12) {
        return frames_.end_effector_pose(actual);
    }
    rotation.normalize();
    const tf2::Matrix3x3 matrix(rotation);
    const tf2::Vector3 origin(anchor_position[0], anchor_position[1], anchor_position[2]);
    const auto to_world = [&matrix, &origin](std::vector<double>& pose) {
        const tf2::Vector3 world = matrix * tf2::Vector3(pose[0], pose[1], pose[2]) + origin;
        pose[0]                  = world.x();
        pose[1]                  = world.y();
        pose[2]                  = world.z();
    };
    to_world(*start);
    to_world(*target);
    return frames_.end_effector_pose_in(world_frame_, actual);
}