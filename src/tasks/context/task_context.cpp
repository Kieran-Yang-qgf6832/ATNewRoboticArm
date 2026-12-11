#include "task_context.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <string>
#include <thread>
#include <utility>

#include <rcl_interfaces/msg/parameter.hpp>
#include <rcl_interfaces/msg/parameter_type.hpp>
#include <rcl_interfaces/msg/parameter_value.hpp>
#include <tf2/exceptions.h>
#include <tf2/time.hpp>

#include <robot_msgs/msg/vector.hpp>

namespace {

/// 旋转角过小（sin(angle/2) 趋近 0）时旋转向量直接取零，避免除零。
constexpr double kMinSinHalfAngle = 1e-9;

/// 任务空间自由度：3 位置 + 3 旋转向量。
constexpr std::size_t kTaskDof = 6;

/// 笛卡尔路点自由度：位置 + 四元数。
constexpr std::size_t kCartWaypointDof = 7;

/// 控制器空闲状态名；切入任何新任务前要求控制器处于该状态。
const char kControllerIdleState[] = "idel";

/// TF 查询最长等待时间，避免 lookupTransform(TimePointZero) 静默使用缓存旧变换。
constexpr double kTfLookupTimeoutSeconds = 0.5;

/// TF 不可用日志的节流周期（毫秒）。
constexpr int kTfWarnThrottleMs = 1000;

/// 把关节名拼成 "a, b, c"，用于 /joint_states 不匹配时的诊断日志。
std::string join_names(const std::vector<std::string>& names) {
    std::string text;
    for (const auto& name : names) {
        if (!text.empty()) {
            text += ", ";
        }
        text += name;
    }
    return text;
}

/**
 * @brief 把轨迹点填充为 *TrajCmd 消息
 * @tparam MessageT 消息类型（CartTrajCmd / JointTrajCmd，字段布局一致）
 * @param points  轨迹点，每点长度必须等于 @p dof
 * @param seconds 与 @p points 一一对应的时刻（秒）
 * @param dof     单点自由度
 * @param msg     输出消息
 * @return true 填充成功；false 参数非法
 */
template <typename MessageT>
bool fill_trajectory_message(
    const std::vector<std::vector<float>>& points, const std::vector<float>& seconds, std::size_t dof,
    MessageT* msg) {
    if (msg == nullptr || points.empty() || points.size() != seconds.size()) {
        return false;
    }

    msg->seconds = seconds;
    msg->position.reserve(points.size());
    for (const auto& point : points) {
        if (point.size() != dof) {
            return false;
        }
        robot_msgs::msg::Vector vector;
        vector.pos = point;
        msg->position.push_back(std::move(vector));
    }
    return true;
}

/**
 * @brief 把路点列表填充为 WaypointTrajCmd 消息
 * @param space    空间类型（WaypointTrajCmd::SPACE_JOINT / SPACE_CARTESIAN）
 * @param waypoints 路点，每点长度必须等于 @p dof
 * @param dof      单点自由度
 * @param total_duration 总时长（秒）；<=0 原样写入 0，表示由控制器自动分配
 * @param msg      输出消息
 * @return true 填充成功；false 参数非法
 */
bool fill_waypoint_message(std::uint8_t space, const std::vector<std::vector<double>>& waypoints, std::size_t dof,
                           double total_duration, robot_msgs::msg::WaypointTrajCmd* msg) {
    if (msg == nullptr || waypoints.empty()) {
        return false;
    }

    msg->space          = space;
    msg->total_duration = static_cast<float>(total_duration > 0.0 ? total_duration : 0.0);
    msg->waypoints.reserve(waypoints.size());
    for (const auto& point : waypoints) {
        if (point.size() != dof) {
            return false;
        }
        robot_msgs::msg::Vector vector;
        vector.pos.reserve(point.size());
        for (const double value : point) {
            if (!std::isfinite(value)) {
                return false;
            }
            vector.pos.push_back(static_cast<float>(value));
        }
        msg->waypoints.push_back(std::move(vector));
    }
    return true;
}

/**
 * @brief 四元数转旋转向量（angle * axis）
 * @param x 四元数 x 分量
 * @param y 四元数 y 分量
 * @param z 四元数 z 分量
 * @param w 四元数 w 分量
 * @param rotation_vector 输出：长度 3 的旋转向量
 *
 * 先把四元数统一到 w >= 0 的等价形式，保证转角落在 [0, pi]，
 * 与控制器 Default6DofTaskSpaceMapping 使用的 Eigen::AngleAxisd 语义一致。
 */
void quaternion_to_rotation_vector(double x, double y, double z, double w, std::vector<double>* rotation_vector) {
    if (rotation_vector == nullptr || rotation_vector->size() != 3) {
        return;
    }

    if (w < 0.0) {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }
    w = std::clamp(w, -1.0, 1.0);

    const double half_angle = std::acos(w);
    const double sin_half   = std::sin(half_angle);
    if (std::abs(sin_half) < kMinSinHalfAngle) {
        rotation_vector->assign(3, 0.0);
        return;
    }

    const double scale = 2.0 * half_angle / sin_half;
    (*rotation_vector)[0] = scale * x;
    (*rotation_vector)[1] = scale * y;
    (*rotation_vector)[2] = scale * z;
}

}  // namespace

TaskContext::TaskContext(const rclcpp::Node::SharedPtr& node, Options options)
    : node_(node)
    , options_(std::move(options)) {
    joint_positions_.assign(options_.joints.size(), 0.0);

    joint_state_sub_ = node_->create_subscription<sensor_msgs::msg::JointState>(
        "joint_states", rclcpp::SensorDataQoS(),
        [this](const sensor_msgs::msg::JointState::SharedPtr msg) { on_joint_state(msg); });

    target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
        options_.target_face_topic, rclcpp::QoS(10),
        [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
    big_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
        options_.big_target_face_topic, rclcpp::QoS(10),
        [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });
    sky_target_face_sub_ = node_->create_subscription<robot_msgs::msg::TargetFace>(
        options_.sky_target_face_topic, rclcpp::QoS(10),
        [this](const robot_msgs::msg::TargetFace::SharedPtr msg) { on_target_face(msg); });

    cart_traj_pub_  = node_->create_publisher<robot_msgs::msg::CartTrajCmd>(options_.cart_traj_topic, 10);
    joint_traj_pub_ = node_->create_publisher<robot_msgs::msg::JointTrajCmd>(options_.joint_traj_topic, 10);
    admittance_pub_ = node_->create_publisher<robot_msgs::msg::AdmittanceCmd>(options_.admittance_topic, 10);

    joint_waypoints_pub_ = node_->create_publisher<robot_msgs::msg::WaypointTrajCmd>("arm_joint_waypoints", 10);
    cart_waypoints_pub_  = node_->create_publisher<robot_msgs::msg::WaypointTrajCmd>("arm_cart_waypoints", 10);

    // 控制器规划成功后发布实际总时长；失败时发布 0.0。
    waypoint_duration_sub_ = node_->create_subscription<std_msgs::msg::Float64>(
        "arm_waypoints_duration", rclcpp::QoS(10),
        [this](const std_msgs::msg::Float64::SharedPtr msg) { on_waypoint_duration(msg); });

    // 笛卡尔轨迹诊断：位姿补偿是否生效、控制器实际使用的 world 锚点。
    // 用控制器发布的锚点做验收参考，才能保证任务层与控制器是同一个世界参考。
    cart_traj_status_sub_ = node_->create_subscription<robot_msgs::msg::CartTrajStatus>(
        "/" + options_.controller_node + "/cart_traj_status", rclcpp::QoS(10),
        [this](const robot_msgs::msg::CartTrajStatus::SharedPtr msg) { on_cart_traj_status(msg); });

    set_param_cli_ = node_->create_client<rcl_interfaces::srv::SetParameters>(
        "/" + options_.controller_node + "/set_parameters");
    get_param_cli_ = node_->create_client<rcl_interfaces::srv::GetParameters>(
        "/" + options_.controller_node + "/get_parameters");

    tf_buffer_   = std::make_unique<tf2_ros::Buffer>(node_->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_, node_, false);
}

bool TaskContext::wait_for_controller(double timeout_sec) const {
    if (!set_param_cli_->wait_for_service(std::chrono::duration<double>(timeout_sec))) {
        RCLCPP_ERROR(
            node_->get_logger(), "service /%s/set_parameters is unavailable; is the controller loaded and active?",
            options_.controller_node.c_str());
        return false;
    }
    return true;
}

bool TaskContext::set_exp_state(const std::string& state_name, double timeout_sec) {
    auto request = std::make_shared<rcl_interfaces::srv::SetParameters::Request>();
    rcl_interfaces::msg::Parameter param;
    param.name               = robot_msgs::contracts::kExpStateParam;
    param.value.type         = rcl_interfaces::msg::ParameterType::PARAMETER_STRING;
    param.value.string_value = state_name;
    request->parameters.push_back(param);

    auto future = set_param_cli_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future, std::chrono::duration<double>(timeout_sec))
        != rclcpp::FutureReturnCode::SUCCESS) {
        RCLCPP_ERROR(node_->get_logger(), "failed to set exp_state=%s", state_name.c_str());
        return false;
    }

    const auto response = future.get();
    if (!response->results.empty() && !response->results.front().successful) {
        RCLCPP_ERROR(
            node_->get_logger(), "set exp_state=%s rejected: %s", state_name.c_str(),
            response->results.front().reason.c_str());
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "exp_state -> %s", state_name.c_str());
    return true;
}

std::string TaskContext::controller_state(double timeout_sec) const {
    if (!get_param_cli_ || !get_param_cli_->wait_for_service(std::chrono::duration<double>(timeout_sec))) {
        return {};
    }

    auto request = std::make_shared<rcl_interfaces::srv::GetParameters::Request>();
    request->names.push_back("current_state");
    auto future = get_param_cli_->async_send_request(request);
    if (rclcpp::spin_until_future_complete(node_, future, std::chrono::duration<double>(timeout_sec))
        != rclcpp::FutureReturnCode::SUCCESS) {
        return {};
    }

    const auto response = future.get();
    if (response->values.empty()) {
        return {};
    }
    return response->values.front().string_value;
}

bool TaskContext::require_controller_idel(const std::string& task_name, double timeout_sec) const {
    // current_state 由控制器的 500 ms wall timer 刷新，切状态后最多滞后一拍，
    // 因此默认只容忍半秒；超时仍不是 idel 就报错，绝不静默把命令发进忙碌的状态机。
    const double wait_sec = timeout_sec >= 0.0 ? timeout_sec : options_.controller_idle_timeout;
    const auto deadline   = std::chrono::steady_clock::now() + std::chrono::duration<double>(wait_sec);
    std::string state;
    while (rclcpp::ok()) {
        state = controller_state(0.5);
        if (state == kControllerIdleState) {
            return true;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        std::this_thread::sleep_for(std::chrono::milliseconds(50));
    }

    RCLCPP_ERROR(
        node_->get_logger(),
        "cannot start %s: arm_controller is in state '%s' instead of '%s' (waited %.1f s); "
        "wait for the previous task to finish or switch the controller back to idel",
        task_name.c_str(), state.empty() ? "<unknown>" : state.c_str(), kControllerIdleState, wait_sec);
    return false;
}

bool TaskContext::wait_for_joint_states(double timeout_sec) {
    rclcpp::WallRate rate(100.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        spin_some();
        if (have_joint_states_) {
            return true;
        }
        rate.sleep();
    }
    RCLCPP_ERROR(
        node_->get_logger(),
        "no usable /joint_states received; is joint_state_broadcaster running? "
        "(expected joints: [%s]; last received: [%s])",
        join_names(options_.joints).c_str(),
        last_joint_names_.empty() ? "<none>" : join_names(last_joint_names_).c_str());
    return false;
}

bool TaskContext::end_effector_pose(std::vector<double>* pose) const {
    return lookup_frame_pose(options_.ee_frame, pose, nullptr, nullptr);
}

bool TaskContext::end_effector_quaternion(std::vector<double>* quaternion) const {
    return lookup_frame_pose(options_.ee_frame, nullptr, quaternion, nullptr);
}

bool TaskContext::end_effector_pose_in(const std::string& parent, std::vector<double>* pose) const {
    return lookup_frame_pose_in(parent, options_.ee_frame, pose, nullptr, nullptr);
}

bool TaskContext::cart_traj_comp_active() const {
    if (!have_cart_anchor_ && !cart_comp_active_) {
        return false;
    }
    const auto age = std::chrono::steady_clock::now() - cart_status_time_;
    if (age > std::chrono::milliseconds(1000)) {
        // 状态话题断流：宁可退回基座系判据，也不要拿陈旧的「补偿中」去算 world 残差。
        return false;
    }
    return cart_comp_active_;
}

bool TaskContext::cart_traj_anchor(std::vector<double>* position, std::vector<double>* quaternion) const {
    if (!have_cart_anchor_ || position == nullptr || quaternion == nullptr) {
        return false;
    }
    *position   = cart_anchor_position_;
    *quaternion = cart_anchor_quaternion_;
    return true;
}

void TaskContext::on_cart_traj_status(const robot_msgs::msg::CartTrajStatus::SharedPtr msg) {
    if (msg == nullptr) {
        return;
    }
    cart_comp_active_   = msg->comp_active;
    cart_status_time_   = std::chrono::steady_clock::now();
    cart_anchor_position_ = {msg->anchor_pose.position.x, msg->anchor_pose.position.y, msg->anchor_pose.position.z};
    cart_anchor_quaternion_ = {msg->anchor_pose.orientation.x, msg->anchor_pose.orientation.y, msg->anchor_pose.orientation.z,
                               msg->anchor_pose.orientation.w};
    have_cart_anchor_   = msg->comp_active;
}

bool TaskContext::lookup_frame_pose(const std::string& frame, std::vector<double>* pose,
                                    std::vector<double>* quaternion, rclcpp::Time* stamp) const {
    return lookup_frame_pose_in(options_.base_frame, frame, pose, quaternion, stamp);
}

bool TaskContext::lookup_frame_pose_in(const std::string& parent, const std::string& frame, std::vector<double>* pose,
                                       std::vector<double>* quaternion, rclcpp::Time* stamp) const {
    if (pose == nullptr && quaternion == nullptr && stamp == nullptr) {
        return false;
    }

    // 本节点的 TF listener 没有专用线程（spin_thread=false），不能给 canTransform 传非零 timeout；
    // 这里用零超时非阻塞探测 + 自旋泵回调实现等价的 0.5 s 等待。
    const auto tf_deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(kTfLookupTimeoutSeconds);
    while (!tf_buffer_->canTransform(parent, frame, tf2::TimePointZero)) {
        if (std::chrono::steady_clock::now() >= tf_deadline) {
            RCLCPP_WARN_THROTTLE(
                node_->get_logger(), *node_->get_clock(), kTfWarnThrottleMs,
                "TF %s -> %s unavailable within %.3fs", parent.c_str(), frame.c_str(), kTfLookupTimeoutSeconds);
            return false;
        }
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(10));
    }

    try {
        const auto transform = tf_buffer_->lookupTransform(parent, frame, tf2::TimePointZero);

        if (pose != nullptr) {
            pose->assign(6, 0.0);
            (*pose)[0] = transform.transform.translation.x;
            (*pose)[1] = transform.transform.translation.y;
            (*pose)[2] = transform.transform.translation.z;

            std::vector<double> rotation_vector(3, 0.0);
            quaternion_to_rotation_vector(
                transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z,
                transform.transform.rotation.w, &rotation_vector);
            (*pose)[3] = rotation_vector[0];
            (*pose)[4] = rotation_vector[1];
            (*pose)[5] = rotation_vector[2];
        }

        if (quaternion != nullptr) {
            quaternion->assign(
                {transform.transform.rotation.x, transform.transform.rotation.y, transform.transform.rotation.z,
                 transform.transform.rotation.w});
        }

        if (stamp != nullptr) {
            *stamp = rclcpp::Time(transform.header.stamp, node_->get_clock()->get_clock_type());
        }
        return true;
    } catch (const tf2::TransformException& error) {
        RCLCPP_WARN_THROTTLE(
            node_->get_logger(), *node_->get_clock(), 2000, "TF %s -> %s lookup failed: %s",
            parent.c_str(), frame.c_str(), error.what());
        return false;
    }
}

bool TaskContext::latest_target_face(const std::string& frame, robot_msgs::msg::TargetFace* msg) const {
    if (msg == nullptr || frame.empty()) {
        return false;
    }
    const auto it = latest_target_faces_.find(frame);
    if (it == latest_target_faces_.end()) {
        return false;
    }
    *msg = it->second;
    return true;
}

bool TaskContext::publish_cart_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds,
                                    std::uint8_t mode, double position_pass_tolerance) const {
    robot_msgs::msg::CartTrajCmd msg;
    if (!fill_trajectory_message(points, seconds, kTaskDof, &msg)) {
        return false;
    }

    msg.mode                    = mode;
    msg.position_pass_tolerance = position_pass_tolerance > 0.0 ? static_cast<float>(position_pass_tolerance) : 0.0f;
    cart_traj_pub_->publish(msg);
    return true;
}

bool TaskContext::publish_joint_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds) const {
    robot_msgs::msg::JointTrajCmd msg;
    if (!fill_trajectory_message(points, seconds, options_.joints.size(), &msg)) {
        return false;
    }

    joint_traj_pub_->publish(msg);
    return true;
}

bool TaskContext::publish_admittance(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds) const {
    robot_msgs::msg::AdmittanceCmd msg;
    if (!fill_trajectory_message(points, seconds, kTaskDof, &msg)) {
        return false;
    }

    admittance_pub_->publish(msg);
    return true;
}

bool TaskContext::publish_joint_waypoints(const std::vector<std::vector<double>>& waypoints, double total_duration) const {
    if (joint_waypoints_pub_ == nullptr) {
        return false;
    }

    robot_msgs::msg::WaypointTrajCmd msg;
    if (!fill_waypoint_message(
            robot_msgs::msg::WaypointTrajCmd::SPACE_JOINT, waypoints, options_.joints.size(), total_duration, &msg)) {
        return false;
    }

    joint_waypoints_pub_->publish(msg);
    return true;
}

bool TaskContext::publish_cart_waypoints(const std::vector<std::vector<double>>& waypoints, double total_duration) const {
    if (cart_waypoints_pub_ == nullptr) {
        return false;
    }

    robot_msgs::msg::WaypointTrajCmd msg;
    if (!fill_waypoint_message(
            robot_msgs::msg::WaypointTrajCmd::SPACE_CARTESIAN, waypoints, kCartWaypointDof, total_duration, &msg)) {
        return false;
    }

    cart_waypoints_pub_->publish(msg);
    return true;
}

void TaskContext::clear_waypoint_duration() {
    waypoint_duration_      = 0.0;
    have_waypoint_duration_ = false;
}

bool TaskContext::wait_for_waypoint_duration(double timeout_sec, double* duration) {
    rclcpp::WallRate rate(50.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(timeout_sec);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        spin_some();
        if (have_waypoint_duration_) {
            if (duration != nullptr) {
                *duration = waypoint_duration_;
            }
            return true;
        }
        rate.sleep();
    }
    return false;
}

void TaskContext::fail(const std::string& message) {
    if (!failed_) {
        failure_message_ = message;
    }
    failed_ = true;
}

void TaskContext::spin_some() {
    rclcpp::spin_some(node_);
}

void TaskContext::on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg) {
    if (msg == nullptr || msg->name.size() != msg->position.size()) {
        return;
    }

    last_joint_names_ = msg->name;

    std::vector<double> positions;
    positions.reserve(options_.joints.size());
    for (const auto& joint : options_.joints) {
        const auto it = std::find(msg->name.begin(), msg->name.end(), joint);
        if (it == msg->name.end()) {
            // 静默 return 会让上层只看到「no usable /joint_states」这种误导信息
            // （实测四轴硬件发布 joint1..4，而 task_runner 默认 joints 是 joint1..joint5）。
            if (!joint_mismatch_reported_) {
                joint_mismatch_reported_ = true;
                RCLCPP_ERROR(
                    node_->get_logger(),
                    "/joint_states is missing joint '%s' (task_runner joints: [%s]; received: [%s]); "
                    "the 'joints' parameter does not match this arm profile "
                    "(6dof: joint1..joint5, 4dof: joint1..joint4)",
                    joint.c_str(), join_names(options_.joints).c_str(), join_names(msg->name).c_str());
            }
            return;
        }
        const auto index = static_cast<std::size_t>(std::distance(msg->name.begin(), it));
        positions.push_back(msg->position[index]);
    }

    joint_positions_   = std::move(positions);
    have_joint_states_ = true;
}

void TaskContext::on_target_face(const robot_msgs::msg::TargetFace::SharedPtr msg) {
    if (msg == nullptr || msg->child_frame_id.empty()) {
        return;
    }
    latest_target_faces_[msg->child_frame_id] = *msg;
}

void TaskContext::on_waypoint_duration(const std_msgs::msg::Float64::SharedPtr msg) {
    if (msg == nullptr) {
        return;
    }
    waypoint_duration_      = msg->data;
    waypoint_duration_time_ = std::chrono::steady_clock::now();
    have_waypoint_duration_ = true;
}
