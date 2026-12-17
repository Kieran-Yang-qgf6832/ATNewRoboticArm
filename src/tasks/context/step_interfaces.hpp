/**
 * @file step_interfaces.hpp
 * @brief 步骤 handler 依赖的窄接口集合
 *
 * 按职责拆分 TaskContext 的能力，handler 只依赖自己需要的那几个接口：
 * - IControllerStateClient：控制器状态切换与查询
 * - IJointStateProvider：关节状态
 * - ITrajectorySink：轨迹指令发布
 * - IFrameProvider：末端/任意帧位姿查询
 * - ITargetFaceProvider：视觉目标面消息
 * - IToolSink：末端执行器开关量
 *
 * TaskContext 作为门面实现全部接口（接入在 handler 迁移阶段完成）。
 */

#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include <rclcpp/time.hpp>
#include <robot_msgs/msg/target_face.hpp>

class IControllerStateClient {
public:
    virtual ~IControllerStateClient() = default;

    /// 等待控制器参数服务可用
    virtual bool wait_for_service(double timeout_sec) const = 0;

    virtual bool set_exp_state(const std::string& state_name, double timeout_sec = 5.0) = 0;

    virtual std::string controller_state(double timeout_sec = 2.0) const = 0;

    virtual bool require_controller_idel(const std::string& task_name, double timeout_sec = -1.0) const = 0;

    virtual void spin_some() = 0;
};

class IJointStateProvider {
public:
    virtual ~IJointStateProvider() = default;

    virtual bool wait_for_joint_states(double timeout_sec) = 0;

    virtual bool have_joint_states() const = 0;

    virtual const std::vector<double>& joint_positions() const = 0;
};

class ITrajectorySink {
public:
    virtual ~ITrajectorySink() = default;

    virtual bool publish_cart_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds,
                                   std::uint8_t mode = 0, double position_pass_tolerance = 0.0) const = 0;

    virtual bool publish_joint_traj(const std::vector<std::vector<float>>& points,
                                    const std::vector<float>& seconds) const = 0;

    virtual bool publish_admittance(const std::vector<std::vector<float>>& points,
                                    const std::vector<float>& seconds) const = 0;

    virtual bool publish_joint_waypoints(const std::vector<std::vector<double>>& waypoints, double total_duration) const = 0;

    virtual bool publish_cart_waypoints(const std::vector<std::vector<double>>& waypoints, double total_duration) const = 0;

    virtual void clear_waypoint_duration() = 0;

    virtual bool wait_for_waypoint_duration(double timeout_sec, double* duration) = 0;
};

class IFrameProvider {
public:
    virtual ~IFrameProvider() = default;

    virtual bool end_effector_pose(std::vector<double>* pose) const = 0;

    virtual bool end_effector_quaternion(std::vector<double>* quaternion) const = 0;

    virtual bool end_effector_pose_in(const std::string& parent, std::vector<double>* pose) const = 0;

    virtual bool lookup_frame_pose(const std::string& frame, std::vector<double>* pose, std::vector<double>* quaternion,
                                   rclcpp::Time* stamp) const = 0;

    virtual bool lookup_frame_pose_in(const std::string& parent, const std::string& frame, std::vector<double>* pose,
                                      std::vector<double>* quaternion, rclcpp::Time* stamp) const = 0;

    virtual bool cart_traj_comp_active() const = 0;

    virtual bool cart_traj_anchor(std::vector<double>* position, std::vector<double>* quaternion) const = 0;
};

class ITargetFaceProvider {
public:
    virtual ~ITargetFaceProvider() = default;

    virtual bool latest_target_face(const std::string& frame, robot_msgs::msg::TargetFace* msg) const = 0;
};

/// 检测器输出模式切换（usb_stereo 的 set_detection_mode 服务）
class IDetectionModeClient {
public:
    virtual ~IDetectionModeClient() = default;

    /// 切换检测模式：all / ground / big_top / idle
    virtual bool set_detection_mode(const std::string& mode, std::string* error) = 0;
};

class IToolSink {
public:
    virtual ~IToolSink() = default;

    virtual bool publish_tool(bool on) = 0;
};