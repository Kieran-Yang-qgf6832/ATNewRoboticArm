#include "solve_ik_service.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/logging.hpp>

#include "arm.hpp"
#include "model_from_urdf.hpp"
#include "task_mapping_factory.hpp"

namespace arm_controller {
namespace {

constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
constexpr double kPositionConvergenceTolerance = 1e-3;
constexpr double kAxisConvergenceToleranceDeg   = 1.0;
constexpr double kAxisAcceptToleranceDeg        = 5.0;
constexpr double kNullspaceWeight               = 0.005;
constexpr int kMaxIterations                    = 100;
/// 与 IKSolver::Tuning::joint_limit_slack 一致：解允许贴住限位，但不允许明显越界
constexpr double kJointLimitTolerance           = 1e-2;

bool all_finite(const std::vector<double>& values) {
    return std::all_of(values.begin(), values.end(), [](double value) { return std::isfinite(value); });
}

} // namespace

SolveIkService::SolveIkService(rclcpp_lifecycle::LifecycleNode::SharedPtr node, const std::string& urdf_path,
                               const std::string& end_effector_frame, const std::string& task_mapping,
                               const std::string& tool_axis_name)
    : node_(std::move(node))
    , model_(std::make_shared<ModelFromURDF>(urdf_path, end_effector_frame))
    , mapping_(make_task_mapping(task_mapping, tool_axis_name))
    , solver_(std::make_shared<ArmSolve>(model_, mapping_)) {
    service_ = node_->create_service<robot_msgs::srv::SolveIK>(
        service_name_, [this](const std::shared_ptr<robot_msgs::srv::SolveIK::Request>& request,
                              std::shared_ptr<robot_msgs::srv::SolveIK::Response> response) {
            handle(request, response);
        });
    RCLCPP_INFO(
        node_->get_logger(), "SolveIK service '~/solve_ik' ready (dof=%d, task_dim=%d, max_iterations=%d)",
        model_->dof(), mapping_->task_dim(), kMaxIterations);
}

SolveIkService::~SolveIkService() = default;

void SolveIkService::handle(const std::shared_ptr<robot_msgs::srv::SolveIK::Request>& request,
                            std::shared_ptr<robot_msgs::srv::SolveIK::Response> response) {
    using Request = robot_msgs::srv::SolveIK::Request;

    std::lock_guard<std::mutex> lock(mutex_);

    const auto reject = [&response](uint8_t code, const std::string& message) {
        response->success    = false;
        response->error_code = code;
        response->message    = message;
        response->joints.clear();
    };

    if (request->mode != Request::MODE_POSITION_TOOL_AXIS && request->mode != Request::MODE_FULL_6DOF) {
        reject(Request::INVALID_REQUEST, "mode must be MODE_POSITION_TOOL_AXIS or MODE_FULL_6DOF");
        return;
    }
    if (request->pose.size() != 6 || !all_finite(request->pose)) {
        reject(Request::INVALID_REQUEST, "pose must contain 6 finite values [x, y, z, rx, ry, rz]");
        return;
    }

    const Eigen::Index dof = model_->dof();
    if (request->seed.size() != static_cast<std::size_t>(dof) || !all_finite(request->seed)) {
        reject(
            Request::INVALID_REQUEST,
            "seed must contain " + std::to_string(dof) + " finite joint values (the current measured joints)");
        return;
    }

    mapping_->set_pose_mode(
        request->mode == Request::MODE_FULL_6DOF ? PoseMode::kFullPose : PoseMode::kPositionAndToolAxis);

    Eigen::VectorXd pose(request->pose.size());
    for (std::size_t i = 0; i < request->pose.size(); ++i) {
        pose(static_cast<Eigen::Index>(i)) = request->pose[i];
    }
    Eigen::VectorXd seed(dof);
    for (Eigen::Index i = 0; i < dof; ++i) {
        seed(i) = request->seed[static_cast<std::size_t>(i)];
    }
    Eigen::VectorXd target(mapping_->task_dim());
    if (!mapping_->target_from_pose(seed, pose, &target)) {
        reject(Request::INVALID_REQUEST, "failed to map the 6D pose into the current task mapping");
        return;
    }

    solver_->set_iteration_limit(kMaxIterations);
    SolveOptions options;
    options.position_convergence_tolerance = kPositionConvergenceTolerance;
    options.position_accept_tolerance      = kPositionConvergenceTolerance;
    options.axis_convergence_tolerance     = kAxisConvergenceToleranceDeg * kDegToRad;
    options.axis_accept_tolerance          = kAxisAcceptToleranceDeg * kDegToRad;
    options.nullspace_weight               = kNullspaceWeight;
    solver_->set_solve_options(options);

    Eigen::VectorXd solution = seed;
    const bool converged     = solver_->inverse_kinematic(target, &solution);
    const std::string diagnostics =
        " residual=" + std::to_string(solver_->last_ik_error_norm())
        + " position_error=" + std::to_string(solver_->last_ik_position_error_norm())
        + " axis_error=" + std::to_string(solver_->last_ik_axis_error_norm())
        + " iterations=" + std::to_string(solver_->last_ik_iterations());

    if (!converged) {
        const auto result = solver_->last_ik_result();
        if (result == IKSolver::SolveResult::Unreachable) {
            reject(Request::UNREACHABLE, "IK did not converge: target is unreachable" + diagnostics);
        } else {
            reject(Request::NUMERICAL_FAILURE, "IK numerical failure" + diagnostics);
        }
        return;
    }

    const Eigen::VectorXd& lower = model_->lower_joint_limit();
    const Eigen::VectorXd& upper = model_->upper_joint_limit();
    for (Eigen::Index i = 0; i < dof; ++i) {
        if (solution(i) < lower(i) - kJointLimitTolerance || solution(i) > upper(i) + kJointLimitTolerance) {
            reject(
                Request::LIMIT_VIOLATION,
                "IK solution violates joint limit at index " + std::to_string(i) + " (q=" + std::to_string(solution(i))
                    + ", limit=[" + std::to_string(lower(i)) + ", " + std::to_string(upper(i)) + "])");
            return;
        }
    }

    response->success    = true;
    response->error_code = Request::OK;
    response->joints.resize(static_cast<std::size_t>(dof));
    for (Eigen::Index i = 0; i < dof; ++i) {
        response->joints[static_cast<std::size_t>(i)] = solution(i);
    }
    response->message = "IK converged" + diagnostics;
}

} // namespace arm_controller