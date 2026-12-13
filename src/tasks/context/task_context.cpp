#include "context/task_context.hpp"

#include <utility>

TaskContext::TaskContext(Options options, IControllerStateClient& controller, IJointStateProvider& joints,
                         ITrajectorySink& trajectory, IFrameProvider& frames, ITargetFaceProvider& target_faces)
    : options_(std::move(options))
    , controller_(controller)
    , joints_(joints)
    , trajectory_(trajectory)
    , frames_(frames)
    , target_faces_(target_faces) {}

void TaskContext::reset_for_task(const TaskParams& params, const TaskTargets& task_targets) {
    params_       = params;
    task_targets_ = task_targets;
    blackboard_   = TaskBlackboard{};
}

void TaskContext::fail(const std::string& message) {
    if (!blackboard_.failed) {
        blackboard_.failure_message = message;
    }
    blackboard_.failed = true;
}
