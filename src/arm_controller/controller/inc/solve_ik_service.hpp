/**
 * @file solve_ik_service.hpp
 * @brief 控制器侧 SolveIK 服务
 *
 * 服务使用**独立的** ModelFromURDF / TaskMapping / ArmSolve 实例，不触碰
 * 实时 FSM 持有的求解器，避免与 500 Hz 控制回路共享未加锁状态。
 */

#pragma once

#include <memory>
#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <robot_msgs/srv/solve_ik.hpp>

class ArmSolve;
class ModelBase;
class TaskMapping;

namespace arm_controller {

class SolveIkService {
public:
    SolveIkService(rclcpp_lifecycle::LifecycleNode::SharedPtr node, const std::string& urdf_path,
                   const std::string& end_effector_frame, const std::string& task_mapping,
                   const std::string& tool_axis_name, double axis_tolerance_deg,
                   double axis_converge_tolerance_deg);

    ~SolveIkService();

    const std::string& service_name() const { return service_name_; }

private:
    void handle(const std::shared_ptr<robot_msgs::srv::SolveIK::Request>& request,
                std::shared_ptr<robot_msgs::srv::SolveIK::Response> response);

    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;
    std::shared_ptr<ModelBase> model_;
    std::shared_ptr<TaskMapping> mapping_;
    std::shared_ptr<ArmSolve> solver_;
    double axis_tolerance_deg_{5.0};
    double axis_converge_tolerance_deg_{1.0};
    rclcpp::Service<robot_msgs::srv::SolveIK>::SharedPtr service_;
    std::string service_name_{"~/solve_ik"};
    std::mutex mutex_;
};

} // namespace arm_controller