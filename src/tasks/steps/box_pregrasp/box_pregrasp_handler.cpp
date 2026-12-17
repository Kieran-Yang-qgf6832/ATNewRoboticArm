#include "steps/box_pregrasp/box_pregrasp_handler.hpp"

#include <algorithm>
#include <cmath>
#include <string>
#include <vector>

#include <rclcpp/logging.hpp>

#include "context/task_blackboard_keys.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_defaults.hpp"
#include "task_manager/step_fields.hpp"

BoxPregraspHandler::BoxPregraspHandler(BoxTargetResolver& target_resolver, BoxTargetStore& target_store,
                                       PregraspPlanner& planner, JointMotion& joint_motion,
                                       IJointStateProvider& joints, IFrameProvider& frames,
                                       const TaskConfig& config, bool box_move_tool_axis,
                                       robot_msgs::tool_axis::ToolAxis tool_axis, TaskContext& context,
                                       rclcpp::Logger logger)
    : target_resolver_(target_resolver)
    , target_store_(target_store)
    , planner_(planner)
    , joint_motion_(joint_motion)
    , joints_(joints)
    , frames_(frames)
    , config_(config)
    , box_move_tool_axis_(box_move_tool_axis)
    , tool_axis_(tool_axis)
    , context_(context)
    , logger_(logger) {}

const StepDescriptor& BoxPregraspHandler::descriptor() const {
    static const StepDescriptor kDescriptor{
        true, "box_pregrasp", false, false, "joint_traj", 0.05,
        {"duration", "tolerance", "frame", "tool_offset", "offset", "pregrasp_distance",
         "pregrasp_search_radius", "pregrasp_search_step"}};
    return kDescriptor;
}

bool BoxPregraspHandler::validate(Step* step, std::string* error) const {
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
        || usage.ui || usage.waypoints) {
        return fail(
            "box_pregrasp accepts only 'duration' / 'tolerance' / 'frame' / 'tool_offset' / 'offset' "
            "/ 'pregrasp_distance' / 'pregrasp_search_radius' / 'pregrasp_search_step'");
    }
    if (usage.offset) {
        if (step->offset.size() != 3) {
            return fail("box_pregrasp needs a 3-element 'offset', got " + std::to_string(step->offset.size()));
        }
        for (const double value : step->offset) {
            if (!std::isfinite(value)) {
                return fail("box_pregrasp offset contains a non-finite value");
            }
        }
    }
    if (step->frame.empty()) {
        step->frame = config_.box_move.frame;
    }
    if (step->has_tool_offset) {
        if (!std::isfinite(step->tool_offset) || step->tool_offset < 0.0) {
            return fail("box_pregrasp 'tool_offset' must be a finite non-negative number");
        }
    } else {
        step->tool_offset = config_.box_move.tool_offset;
    }
    if (!(step->tolerance > 0.0)) {
        step->tolerance = step_defaults::kPregraspTolerance;
    }
    if (!(step->duration > 0.0)) {
        step->duration = 4.0;
    }
    if (step->pregrasp_distance < 0.0 || step->pregrasp_search_radius < 0.0 || step->pregrasp_search_step < 0.0) {
        return fail("box_pregrasp search distances must be non-negative");
    }
    return true;
}

StepResult BoxPregraspHandler::run(const Step& step) {
    std::string frame = step.frame;
    if (frame == task_blackboard_keys::kFrameAuto) {
        if (!context_.get_string(task_blackboard_keys::kHandoverTargetFrame, &frame) || frame.empty()) {
            return StepResult::failure(
                "box_pregrasp: frame is 'auto' but shared data has no handover.target_frame");
        }
    }

    BoxTargetSnapshot snapshot;
    std::string error;
    if (!target_resolver_.acquire(frame, &snapshot, &error)) {
        return StepResult::failure("box_pregrasp: " + error);
    }
    target_store_.store(snapshot);

    BoxGoal goal;
    if (!target_resolver_.resolve_goal(
            snapshot, step.tool_offset, step.offset, box_move_tool_axis_, tool_axis_, &goal, &error)) {
        return StepResult::failure("box_pregrasp: " + error);
    }

    if (!joints_.have_joint_states() || joints_.joint_positions().size() != config_.joint_count) {
        return StepResult::failure("box_pregrasp: no valid /joint_states before pregrasp search");
    }
    const std::vector<double> current_joints = joints_.joint_positions();

    std::vector<double> current_pose;
    std::vector<double> current_quaternion;
    if (!frames_.end_effector_pose(&current_pose) || !frames_.end_effector_quaternion(&current_quaternion)
        || current_pose.size() < 3) {
        return StepResult::failure("box_pregrasp: cannot read current end-effector pose (TF unavailable)");
    }
    const std::vector<double> current_position(current_pose.begin(), current_pose.begin() + 3);

    PregraspConfig effective = config_.pregrasp;
    if (step.pregrasp_distance > 0.0) {
        effective.distance = step.pregrasp_distance;
    }
    if (step.pregrasp_search_radius > 0.0) {
        effective.search_radius = step.pregrasp_search_radius;
    }
    if (step.pregrasp_search_step > 0.0) {
        effective.search_step = step.pregrasp_search_step;
    }

    RCLCPP_INFO(
        logger_,
        "box_pregrasp: frame '%s', target age %.3f s, box goal [%.3f %.3f %.3f], normal [%.3f %.3f %.3f], "
        "distance %.3f m, search_radius %.3f m, search_step %.3f m",
        frame.c_str(), snapshot.age, goal.position[0], goal.position[1], goal.position[2], goal.normal[0],
        goal.normal[1], goal.normal[2], effective.distance, effective.search_radius, effective.search_step);

    const PregraspResult planned = planner_.plan(
        goal, current_joints, current_position, current_quaternion, box_move_tool_axis_, effective);
    if (!planned.success) {
        return StepResult::failure("box_pregrasp: " + planned.message);
    }

    if (planned.joints.size() != current_joints.size()) {
        return StepResult::failure(
            "box_pregrasp: SolveIK returned " + std::to_string(planned.joints.size()) + " joints, expected "
            + std::to_string(current_joints.size()));
    }

    RCLCPP_INFO(
        logger_,
        "box_pregrasp: selected %s (+%.3f m), target [%.3f %.3f %.3f], %d IK attempt(s); moving in %.2f s",
        planned.direction.c_str(), planned.offset_distance, planned.position[0], planned.position[1],
        planned.position[2], planned.attempts, step.duration);

    Step joint_step;
    joint_step.type      = "joint_move";
    joint_step.duration  = step.duration;
    joint_step.tolerance = step.tolerance;
    joint_step.target    = planned.joints;

    const StepResult motion = joint_motion_.run_joint_move(joint_step);
    if (!motion.ok) {
        return StepResult::failure("box_pregrasp joint_move: " + motion.message);
    }
    RCLCPP_INFO(logger_, "box_pregrasp: reached pregrasp, ready for box_move");
    return StepResult::success();
}