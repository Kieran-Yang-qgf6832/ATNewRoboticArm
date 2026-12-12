/**
 * @file task_context.hpp
 * @brief 任务层与 arm_controller 之间的 ROS 接口集合声明
 *
 * 所有任务共享同一个 TaskContext，用于：
 * - 通过 @c exp_state 参数服务请求控制器切换控制模式（idel/reset/cart_traj/...）；
 * - 订阅 @c /joint_states 获取当前关节角；
 * - 通过 TF 查询末端位姿（base_frame -> ee_frame），作为笛卡尔轨迹起点；
 * - 向 @c /arm_cart_traj、@c /arm_joint_traj 分别发布笛卡尔/关节轨迹指令，
 *   向 @c /arm_admittance 发布导纳期望轨迹指令；
 * - 记录任务链的运行失败信息（共享黑板）。
 *
 * @see TaskExecutor
 *
 * @author lyz
 * @date 2026-09-30
 * @version 0.0.0
 */

#pragma once

#include <chrono>
#include <map>
#include <memory>
#include <cstdint>
#include <string>
#include <vector>

#include <rcl_interfaces/srv/set_parameters.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/float64.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <robot_msgs/contracts.hpp>
#include <robot_msgs/msg/admittance_cmd.hpp>
#include <robot_msgs/msg/cart_traj_cmd.hpp>
#include <robot_msgs/msg/cart_traj_status.hpp>
#include <robot_msgs/msg/joint_traj_cmd.hpp>
#include <robot_msgs/msg/target_face.hpp>
#include <robot_msgs/msg/waypoint_traj_cmd.hpp>

#include "step_interfaces.hpp"

/**
 * @brief 任务层共享上下文
 *
 * @note 本类持有话题订阅、服务客户端与 TF 监听，生命周期应与 runner 节点一致。
 * @warning 不提供任何实时保证，仅可在普通 ROS 回调/主线程中使用。
 */
class TaskContext : public IControllerStateClient,
                    public IJointStateProvider,
                    public ITrajectorySink,
                    public IFrameProvider,
                    public ITargetFaceProvider {
public:
    /**
     * @brief 上下文配置
     */
    struct Options {
        std::string controller_node{robot_msgs::contracts::kControllerNodeName}; ///< 控制器节点名，用于拼接参数服务名
        std::vector<std::string> joints{                 ///< 关节顺序，需与臂型总配置一致
            "joint1", "joint2", "joint3", "joint4", "joint5"};
        std::string cart_traj_topic{robot_msgs::contracts::kArmCartTrajTopic};     ///< 笛卡尔轨迹话题
        std::string joint_traj_topic{robot_msgs::contracts::kArmJointTrajTopic};   ///< 关节轨迹话题
        std::string admittance_topic{"arm_admittance"};   ///< 导纳期望轨迹话题
        std::string base_frame{robot_msgs::contracts::kBaseFrame};                 ///< 末端位姿参考系
        std::string world_frame{"world"};                 ///< world 参考系（位姿补偿开启时的验收参考）
        std::string ee_frame{"link6"};                  ///< 末端执行器坐标系；由臂型 profile 覆盖
        std::string target_face_topic{robot_msgs::contracts::kTargetFaceTopic};       ///< 单目标链路（red_quad/r1_block）
        std::string big_target_face_topic{robot_msgs::contracts::kTargetFaceBigTopic}; ///< 大地块目标面消息
        std::string sky_target_face_topic{robot_msgs::contracts::kTargetFaceSkyTopic}; ///< 天空块目标面消息
        double controller_idle_timeout{0.5};              ///< 切入新任务前等待控制器进入 idel 的最长时间（秒）
    };

    /**
     * @brief 构造函数，创建订阅/发布/服务客户端与 TF 监听
     * @param node    runner 节点
     * @param options 上下文配置
     */
    TaskContext(const rclcpp::Node::SharedPtr& node, Options options);

    /// @return runner 节点
    rclcpp::Node::SharedPtr node() const { return node_; }

    /// @return 上下文配置
    const Options& options() const { return options_; }

    /**
     * @brief 等待 arm_controller 的参数服务可用
     * @param timeout_sec 超时时间（秒）
     * @return true 服务可用
     */
    bool wait_for_controller(double timeout_sec) const;

    /**
     * @brief 通过参数服务把 arm_controller 的 @c exp_state 置为指定状态
     * @param state_name  目标状态名，如 "idel" / "reset" / "cart_traj"
     * @param timeout_sec 服务调用超时（秒）
     * @return true 设置成功
     */
    bool set_exp_state(const std::string& state_name, double timeout_sec = 5.0);

    /**
     * @brief 读取控制器当前**实际**所处的状态
     *
     * 读取 @c arm_controller 的 @c current_state 参数（由控制器 500 ms wall timer
     * 刷新，发布在话题 @c ~/state 上）。这是与 @c exp_state（期望状态）不同的量：
     * 前者是"现在真的在做什么"，后者只是"想做什么"。
     *
     * @param timeout_sec 服务调用超时（秒）
     * @return 状态名；服务不可用、参数不存在或类型不符时返回空字符串
     */
    std::string controller_state(double timeout_sec = 2.0) const;

    /**
     * @brief 切入新任务前的门禁检查：控制器必须处于 @c idel
     *
     * 任务层切状态只是往 @c exp_state 写一个字符串，控制器状态机（尤其卡在
     * @c reset 时）不一定消费；若此时直接发轨迹，命令会被静默丢弃。这里先轮询
     * 确认控制器确实空闲，非 @c idel 时打 ERROR 并由调用方判失败。
     *
     * @param task_name   调用方任务名，仅用于日志
     * @param timeout_sec 最长等待时间（秒，默认取 @c Options::controller_idle_timeout）；
     *                    期间一旦读到 @c idel 立即返回
     * @return true 控制器处于 @c idel，可以执行新任务
     *
     * @note @c current_state 由控制器 500 ms wall timer 刷新，切状态后最多滞后一拍，
     *       因此默认给 0.5 s 等待；把 @c Options::controller_idle_timeout 设为 0 即可
     *       变成"严格立即检查"，代价是刚切完状态的任务可能被误判为忙。
     */
    bool require_controller_idel(const std::string& task_name, double timeout_sec = -1.0) const;

    /**
     * @brief 自旋等待至少一帧可用的 /joint_states
     * @param timeout_sec 超时时间（秒）
     * @return true 已收到有效关节状态
     */
    bool wait_for_joint_states(double timeout_sec);

    /// @return 是否已收到过有效关节状态
    bool have_joint_states() const { return have_joint_states_; }

    /// @return 最近一帧与 @c Options::joints 顺序对齐的关节角（弧度）
    const std::vector<double>& joint_positions() const { return joint_positions_; }

    /**
     * @brief 查询末端执行器当前位姿
     * @param pose 输出：6 维任务空间向量 [x, y, z, rx, ry, rz]，旋转部分为旋转向量
     * @return true 查询成功；false TF 不可用（未收到 TF 或坐标系不存在）
     */
    bool end_effector_pose(std::vector<double>* pose) const;

    /**
     * @brief 查询末端执行器当前姿态四元数
     * @param quaternion 输出：[x, y, z, w]，与 @ref end_effector_pose 同一坐标系
     * @return true 查询成功；false TF 不可用
     * @note pos_move 步骤用它计算运动前后的姿态夹角（漂移量测）。
     */
    bool end_effector_quaternion(std::vector<double>* quaternion) const;

    /**
     * @brief 查询末端位姿，参考系可指定
     * @param parent 参考系（如 @c "world"）
     * @param pose   输出：6 维任务空间向量 [x, y, z, rx, ry, rz]
     * @return true 查询成功；false TF 不可用
     * @note 只有 base_motion_tf_node（或底盘）发布了 world→base_link 时 @c "world" 才可用。
     */
    bool end_effector_pose_in(const std::string& parent, std::vector<double>* pose) const;

    /**
     * @brief 控制器是否正在做 world 位姿补偿
     *
     * 读 @c /<controller>/cart_traj_status 的 @c comp_active。消息超过 1 s 未更新时按
     * false 处理：宁可退回基座系判据，也不要拿一份陈旧的「补偿中」去算 world 残差。
     *
     * @return true 补偿确实在生效
     */
    bool cart_traj_comp_active() const;

    /**
     * @brief 控制器实际使用的 world 锚点位姿
     * @param position   输出：锚点位置（world 系）
     * @param quaternion 输出：[x, y, z, w]
     * @return true 已收到带锚点的 status
     * @note 用控制器自己发布的锚点，任务层与控制器才是同一个世界参考（否则差一个
     *       「发送到进状态」的间隔，基座 0.15 m/s 下就是毫米级系统误差）。
     */
    bool cart_traj_anchor(std::vector<double>* position, std::vector<double>* quaternion) const;

    /**
     * @brief 查询任意 TF 帧在基座系下的位姿
     * @param frame       目标帧名（如 "target_face"）
     * @param pose        输出：6 维任务空间向量 [x, y, z, rx, ry, rz]；可为 nullptr
     * @param quaternion  输出：[x, y, z, w]；可为 nullptr
     * @param stamp       输出：该 TF 的时间戳；可为 nullptr
     * @return true 查询成功；false TF 不可用（帧不存在、链断裂或查询超时）
     */
    bool lookup_frame_pose(const std::string& frame, std::vector<double>* pose, std::vector<double>* quaternion,
                           rclcpp::Time* stamp) const;

    /**
     * @brief 查询任意 TF 帧在指定参考系下的位姿
     * @param parent      参考系（如 @c "base_link" / @c "world"）
     * @param frame       目标帧名
     * @param pose        输出：6 维任务空间向量；可为 nullptr
     * @param quaternion  输出：[x, y, z, w]；可为 nullptr
     * @param stamp       输出：TF 时间戳；可为 nullptr
     * @return true 查询成功
     */
    bool lookup_frame_pose_in(const std::string& parent, const std::string& frame, std::vector<double>* pose,
                              std::vector<double>* quaternion, rclcpp::Time* stamp) const;

    /**
     * @brief 读取指定 frame 的最近一帧视觉目标面消息
     * @param frame 目标帧名（与 TargetFace.child_frame_id 一致）
     * @param msg 输出：消息副本
     * @return true 已收到该 frame 的至少一帧；false 尚未收到
     * @note @c box_move 用它检查 valid、child_frame_id 与时间戳新鲜度。
     */
    bool latest_target_face(const std::string& frame, robot_msgs::msg::TargetFace* msg) const;

    /**
     * @brief 发布笛卡尔轨迹指令
     * @param points  轨迹点，每个点为 6 维任务空间向量
     * @param seconds 与 @p points 一一对应的时刻（相对轨迹起点，秒）
     * @param mode    任务空间模式：0 = 完整 6 维位姿（默认），1 = 只约束位置
     *                （见 CartTrajCmd.msg 的 MODE_* 常量）
     * @param position_pass_tolerance 位置**通过**容差（米）：控制器收敛判据不变，
     *                跑完未收敛时停在最近可达位姿，位置误差在该值以内仍执行。
     *                0 = 沿用控制器参数（严格）。只对位置约束模式有效。
     * @return true 发布成功；false 参数非法
     * @note 速度/加速度前馈留空，控制器按 0 处理。
     */
    bool publish_cart_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds,
                           std::uint8_t mode = 0, double position_pass_tolerance = 0.0) const;

    /**
     * @brief 发布关节空间轨迹指令
     * @param points  轨迹点，每个点为关节角向量（长度等于关节数）
     * @param seconds 与 @p points 一一对应的时刻（相对轨迹起点，秒）
     * @return true 发布成功；false 参数非法
     * @note 速度/加速度前馈留空，控制器按 0 处理。
     */
    bool publish_joint_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds) const;

    /**
     * @brief 发布导纳控制的期望轨迹指令
     * @param points  轨迹点，每个点为 6 维任务空间向量
     * @param seconds 与 @p points 一一对应的时刻（相对轨迹起点，秒）
     * @return true 发布成功；false 参数非法
     * @note 只填充 @c seconds 与 @c position；@c AdmittanceCmd.force 当前控制器未使用
     *       （外部力由控制器用实测力矩与模型力矩之差自行估计）。
     */
    bool publish_admittance(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds) const;

    /**
     * @brief 发布关节空间多路点轨迹指令（@c arm_joint_waypoints）
     * @param waypoints       路点列表，每点长度必须等于关节数
     * @param total_duration  总时长（秒）；<=0 原样写入 0，表示由控制器自动分配
     * @return true 发布成功；false 参数非法或发布器不可用
     * @note 调用方应在发布**之前**调用 @ref clear_waypoint_duration()，否则可能读到上一条
     *       轨迹遗留的时长响应。
     */
    bool publish_joint_waypoints(const std::vector<std::vector<double>>& waypoints, double total_duration) const;

    /**
     * @brief 发布笛卡尔空间多路点轨迹指令（@c arm_cart_waypoints）
     * @param waypoints       路点列表，每点为 [x, y, z, qx, qy, qz, qw]
     * @param total_duration  总时长（秒）；<=0 原样写入 0，表示由控制器自动分配
     * @return true 发布成功；false 参数非法或发布器不可用
     */
    bool publish_cart_waypoints(const std::vector<std::vector<double>>& waypoints, double total_duration) const;

    /// 清空「已收到多路点规划时长」标志；必须在发布路点之前调用。
    void clear_waypoint_duration();

    /**
     * @brief 自旋等待控制器发布多路点轨迹的规划总时长（@c arm_waypoints_duration）
     * @param timeout_sec 超时时间（秒）
     * @param duration    输出：规划总时长（秒）；0 表示控制器拒绝了该轨迹
     * @return true 在超时前收到消息；false 超时
     */
    bool wait_for_waypoint_duration(double timeout_sec, double* duration);

    /**
     * @brief 记录任务链不可恢复错误
     * @param message 错误描述
     */
    void fail(const std::string& message);

    /// @return 任务链是否已出现不可恢复错误
    bool failed() const { return failed_; }

    /// @return 错误描述
    const std::string& failure_message() const { return failure_message_; }

    /// 非阻塞处理一次回调（订阅与 TF）。
    void spin_some();

private:
    /**
     * @brief /joint_states 回调，缓存与 @c Options::joints 顺序对齐的关节角
     * @param msg 关节状态消息
     * @note 缺失任一关节或长度不足时忽略本帧。
     */
    void on_joint_state(const sensor_msgs::msg::JointState::SharedPtr msg);

    /**
     * @brief 目标面回调，按 child_frame_id 缓存最近一帧视觉目标面
     * @param msg 目标面消息
     */
    void on_target_face(const robot_msgs::msg::TargetFace::SharedPtr msg);

    /**
     * @brief /arm_waypoints_duration 回调，缓存控制器规划出的总时长
     * @param msg 时长消息（std_msgs/Float64）；0 表示控制器拒绝了上一条路点轨迹
     */
    void on_waypoint_duration(const std_msgs::msg::Float64::SharedPtr msg);

    /**
     * @brief /<controller>/cart_traj_status 回调，缓存补偿开关与 world 锚点
     * @param msg 控制器笛卡尔轨迹诊断消息
     */
    void on_cart_traj_status(const robot_msgs::msg::CartTrajStatus::SharedPtr msg);

    rclcpp::Node::SharedPtr node_; ///< runner 节点
    Options options_;              ///< 上下文配置

    std::vector<double> joint_positions_;  ///< 最近一帧对齐后的关节角
    bool have_joint_states_{false};        ///< 是否已收到有效关节状态
    /// 最近一帧 /joint_states 的关节名；等待超时时打印，用于区分「broadcaster 没起」与
    /// 「joints 参数与臂型不匹配」。
    std::vector<std::string> last_joint_names_;
    /// 缺失关节的 ERROR 只打一次，避免 /joint_states 高频回调刷屏。
    bool joint_mismatch_reported_{false};
    std::map<std::string, robot_msgs::msg::TargetFace> latest_target_faces_; ///< 按 child_frame_id 缓存的目标面
    double waypoint_duration_{0.0};                  ///< 最近一次路点轨迹的规划总时长（秒）
    bool have_waypoint_duration_{false};             ///< 是否已收到规划时长响应
    std::chrono::steady_clock::time_point waypoint_duration_time_{}; ///< 收到规划时长的墙钟时刻

    bool cart_comp_active_{false};                    ///< 控制器最近一次报告的补偿生效位
    bool have_cart_anchor_{false};                    ///< 是否收到过有效锚点
    std::vector<double> cart_anchor_position_{3, 0.0};       ///< 锚点位置（world）
    std::vector<double> cart_anchor_quaternion_{4, 0.0};     ///< 锚点姿态 [x, y, z, w]
    std::chrono::steady_clock::time_point cart_status_time_{}; ///< 收到 status 的墙钟时刻

    rclcpp::Subscription<sensor_msgs::msg::JointState>::SharedPtr joint_state_sub_; ///< /joint_states 订阅
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr target_face_sub_;      ///< 单目标链路订阅
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr big_target_face_sub_;  ///< 大地块目标面订阅
    rclcpp::Subscription<robot_msgs::msg::TargetFace>::SharedPtr sky_target_face_sub_;  ///< 天空块目标面订阅
    rclcpp::Subscription<std_msgs::msg::Float64>::SharedPtr waypoint_duration_sub_; ///< /arm_waypoints_duration 订阅
    /// /<controller>/cart_traj_status 订阅（world 位姿补偿的生效标志与锚点）
    rclcpp::Subscription<robot_msgs::msg::CartTrajStatus>::SharedPtr cart_traj_status_sub_;
    rclcpp::Publisher<robot_msgs::msg::CartTrajCmd>::SharedPtr cart_traj_pub_;       ///< 笛卡尔轨迹发布
    rclcpp::Publisher<robot_msgs::msg::JointTrajCmd>::SharedPtr joint_traj_pub_;     ///< 关节轨迹发布
    rclcpp::Publisher<robot_msgs::msg::AdmittanceCmd>::SharedPtr admittance_pub_;    ///< 导纳期望轨迹发布
    /// 多路点轨迹发布（关节空间 / 笛卡尔空间）
    rclcpp::Publisher<robot_msgs::msg::WaypointTrajCmd>::SharedPtr joint_waypoints_pub_;
    rclcpp::Publisher<robot_msgs::msg::WaypointTrajCmd>::SharedPtr cart_waypoints_pub_;
    rclcpp::Client<rcl_interfaces::srv::SetParameters>::SharedPtr set_param_cli_;    ///< exp_state 参数服务客户端
    rclcpp::Client<rcl_interfaces::srv::GetParameters>::SharedPtr get_param_cli_;   ///< current_state 参数服务客户端

    std::unique_ptr<tf2_ros::Buffer> tf_buffer_;                 ///< TF 缓冲
    std::shared_ptr<tf2_ros::TransformListener> tf_listener_;    ///< TF 监听

    bool failed_{false};            ///< 任务链是否失败
    std::string failure_message_;   ///< 失败描述
};

