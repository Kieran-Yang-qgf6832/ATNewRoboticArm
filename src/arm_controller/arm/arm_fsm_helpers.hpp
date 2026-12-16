#pragma once

#include <any>
#include <cstddef>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <rclcpp/time.hpp>

#include <robot_msgs/msg/vector.hpp>

#include "hold_gravity_feedforward.hpp"
#include "task.hpp"
#include "trajectory.hpp"

class FSMArmControlFactory;

namespace arm_fsm_detail {

inline constexpr int kMaxArmTrajectoryPoints = 8;
inline constexpr std::size_t kCartesianWaypointDim = 7;
inline const std::string kIdelStateName = "idel";
inline constexpr double kDegToRad = 3.14159265358979323846 / 180.0;
inline constexpr int kMaxPrecheckSamples = 3;
inline constexpr double kMaxPositionPassTolerance = 10.0;
inline constexpr double kTrajectoryBoundaryDeviationWarn = 0.1;
inline constexpr double kCartJointLimitSlack = 1e-9;
inline constexpr double kMaxTestTorque = 5.0;
inline constexpr double kMaxTestPulseDuration = 0.5;
inline constexpr double kTestTorqueArmTimeout = 30.0;
inline constexpr int kIdleFfRearmSamples = 3;
inline constexpr double kIdleFfRearmLinearAccel = 0.05;
inline constexpr double kIdleFfRearmAngularAccel = 0.05;

int model_dof_from_context(std::any ctx);
bool compute_gravity_torque(
    FSMArmControlFactory* factory, std::size_t joint_count, Eigen::VectorXd* joint_pos, const Eigen::VectorXd& zero,
    Eigen::VectorXd* gravity_torque, const char* state_name);
/// 把当前负载的完整刚体力矩累加到 joint_torque；sign=-1 用于 measure 扣除。
bool accumulate_payload_torque(
    FSMArmControlFactory* factory, const Eigen::VectorXd& q, const Eigen::VectorXd& dq, const Eigen::VectorXd& ddq,
    Eigen::VectorXd* joint_torque, double sign = 1.0);
void latch_joint_position(FSMArmControlFactory* factory, std::size_t joint_count, std::vector<float>* hold_position);
void latch_command_position(
    FSMArmControlFactory* factory, std::size_t joint_count, std::vector<float>* hold_position, const char* state_name);
void rebase_first_point_on_last_command(
    FSMArmControlFactory* factory, std::size_t joint_count, Trajectory* traj, const char* state_name);
void write_hold_command(
    FSMArmControlFactory* factory, std::size_t joint_count, const std::vector<float>& hold_position,
    const std::vector<float>& default_kp, const std::vector<float>& default_kd,
    HoldGravityFeedforward* gravity, const char* state_name);
void load_default_gains(
    FSMArmControlFactory* factory, std::size_t joint_count, std::vector<double>* default_kp_param,
    std::vector<double>* default_kd_param, std::vector<float>* default_kp, std::vector<float>* default_kd);
bool trajectory_finished(const Trajectory& traj, const rclcpp::Time& start_time, const rclcpp::Time& time);
bool load_trajectory_from_message(
    const std::vector<robot_msgs::msg::Vector>& points, const std::vector<float>& seconds, std::size_t dof,
    Trajectory* traj);
bool load_task_trajectory_from_message(
    const TaskMapping& mapping, const Eigen::VectorXd& seed, const std::vector<robot_msgs::msg::Vector>& points,
    const std::vector<float>& seconds, Trajectory* traj, Eigen::VectorXd* task_point, std::string* why);
Eigen::VectorXd resolve_waypoint_limit(
    FSMArmControlFactory* factory, std::size_t joint_count, const char* name, double fallback,
    const Eigen::VectorXd* model_upper);
bool quaternion_to_rotation_vector(double x, double y, double z, double w, Eigen::VectorXd* rotation_vector);

}  // namespace arm_fsm_detail
