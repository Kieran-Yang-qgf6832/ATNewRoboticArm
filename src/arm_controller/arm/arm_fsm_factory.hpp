/**
 * @file arm_fsm_factory.hpp
 * @brief 机械臂有限状态机工厂类声明
 *
 * 负责创建并注册所有机械臂控制状态，持有机器人模型、任务空间映射、
 * 运动学/动力学求解器以及当前状态和指令 buffer。
 * 是连接 ROS 2 控制器接口与 FSM 状态调度层的桥梁。
 *
 * @author lyz
 * @date 2026-09-28
 * @version 0.0.0
 *
 * @see FSMFactory
 * @see FSM
 * @see ModelFromURDF
 * @see Default6DofTaskSpaceMapping
 * @see ArmSolve
 * @see arm_fsm.hpp
 */

#pragma once

#include <atomic>

#include "arm.hpp"
#include "arm_fsm.hpp"
#include "base_motion_provider.hpp"
#include "default4dof_task.hpp"
#include "default6dof_task.hpp"
#include "xz_axis2d_task.hpp"
#include "fsm_factory.hpp"
#include "model_from_urdf.hpp"
#include "modelbase.hpp"
#include "task.hpp"

#include <cstddef>
#include <memory>
#include <rclcpp/qos.hpp>
#include <stdexcept>
#include <robot_msgs/contracts.hpp>
#include <robot_msgs/tool_axis.hpp>
#include <robot_msgs/msg/detail/joint_traj_cmd__struct.hpp>
#include <string>
#include <vector>

#include <array>
#include <atomic>
#include <cmath>
#include <cstdint>
#include <cstring>

#include <rclcpp_lifecycle/lifecycle_node.hpp>
#include <robot_msgs/msg/motor_cmd.hpp>
#include <robot_msgs/msg/motor_state.hpp>

/**
 * @brief 机械臂 FSM 工厂类
 *
 * 继承自 FSMFactory，在构造时完成以下初始化：
 * - 加载 URDF 机器人模型（ModelFromURDF）
 * - 创建 6 自由度任务空间映射（Default6DofTaskSpaceMapping）
 * - 构建运动学/动力学求解器（ArmSolve）
 * - 注册全部 8 个控制状态
 * - 设置初始状态为 "idel"
 *
 * @note 所有状态共享此工厂持有的模型、求解器和 buffer
 * @warning 构造时需确保 ROS 2 节点已加载所有必要参数
 *
 * @see FSMFactory
 * @see IDELState
 * @see ResetState
 * @see CartTrajState
 * @see JointTrajState
 * @see ServoState
 * @see AdmittanceState
 * @see TeachPendantState
 * @see ParamterMeasureState
 */
class FSMArmControlFactory : public FSMFactory {
public:
    /**
     * @brief 构造函数
     * @param node ROS 2 生命周期节点共享指针，用于参数加载和话题订阅
     * @note 构造时自动加载 URDF 模型并注册所有状态
     * @throws std::runtime_error 当 URDF 文件加载失败时可能抛出
     */
    FSMArmControlFactory(rclcpp_lifecycle::LifecycleNode::SharedPtr node) {
        node_ = node;
        const std::string end_effector_frame =
            node->has_parameter("end_effector_frame") ? node->get_parameter("end_effector_frame").as_string() : "link6";
        model_ = std::make_shared<ModelFromURDF>(node->get_parameter("urdf_path").as_string(), end_effector_frame);

        // 任务空间映射由臂型配置的 task_mapping 决定；必须在 ArmSolve 构造前选好，
        // 否则 IKSolver 会持有错误的映射对象。
        const std::string task_mapping =
            node->has_parameter("task_mapping") ? node->get_parameter("task_mapping").as_string() : "full_6dof";
        const std::string tool_axis_name =
            node->has_parameter("tool_axis") ? node->get_parameter("tool_axis").as_string() : "";
        robot_msgs::tool_axis::ToolAxis tool_axis;
        if (!robot_msgs::tool_axis::parse(tool_axis_name, &tool_axis)) {
            throw std::runtime_error(
                "tool_axis='" + tool_axis_name + "' 非法或缺失：臂型配置必须提供 "
                "plus_x/minus_x/plus_y/minus_y/plus_z/minus_z");
        }
        const auto local_components = robot_msgs::tool_axis::unit(tool_axis);
        const Eigen::Vector3d local_tool_axis(
            local_components[0], local_components[1], local_components[2]);

        if (task_mapping == "full_6dof") {
            auto mapping = std::make_shared<Default6DofTaskSpaceMapping>();
            mapping->set_tool_axis(local_tool_axis);
            task_map_ = mapping;
        } else if (task_mapping == "tool_axis_5d") {
            auto mapping = std::make_shared<Default6DofTaskSpaceMapping>();
            mapping->set_roll_free(true);
            mapping->set_tool_axis(local_tool_axis);
            task_map_ = mapping;
        } else if (task_mapping == "xyz_q4") {
            task_map_ = std::make_shared<Default4DofTaskSpaceMapping>();
        } else if (task_mapping == "xz_axis2d") {
            if (tool_axis != robot_msgs::tool_axis::ToolAxis::MinusX) {
                throw std::runtime_error("xz_axis2d 只支持 tool_axis=minus_x，收到 '" + tool_axis_name + "'");
            }
            // 让出 y 位置、改控工具 -x 指向（yaw/pitch），2026-12-02 新增。
            task_map_ = std::make_shared<XZAxis2DTaskMapping>();
        } else {
            throw std::runtime_error("task_mapping must be full_6dof, tool_axis_5d, xyz_q4 or xz_axis2d");
        }
        task_dof_  = static_cast<std::size_t>(task_map_->task_dim());
        arm_solve_ = std::make_shared<ArmSolve>(model_, task_map_); // 加载机器人模型

        // 基座状态只订阅一次，inertial_hold / idel / 运动态共用同一帧。
        // 参数由控制器在构造工厂之前 auto_declare；工具类若直接构造工厂而没有该参数，
        // 这里跳过订阅（等价于「永远没有基座样本」，各状态按缺省降级）。
        if (node != nullptr && node->has_parameter("base_motion_topic")) {
            base_motion_ =
                std::make_shared<arm_controller::BaseMotionProvider>(node, node->get_parameter("base_motion_topic").as_string());
        }


        register_fsm(std::make_unique<IDELState>("idel", this));                  // 机械臂锁定在当前位置
        register_fsm(std::make_unique<ResetState>("reset", this));                // 机械臂复位
        register_fsm(std::make_unique<CartTrajState>("cart_traj", this));         // 执行笛卡尔轨迹
        register_fsm(std::make_unique<JointTrajState>("joint_traj", this));       // 执行关节空间轨迹
        register_fsm(std::make_unique<ServoState>("servo", this));                // 伺服动作，接收速度指令，将指令积分作为期望位置
        register_fsm(std::make_unique<AdmittanceState>("admittance", this));      // 导纳控制
        register_fsm(std::make_unique<TeachPendantState>("teach_pendant", this)); // 示教器，可外力拖动，可配置带阻尼，重力补偿
        register_fsm(std::make_unique<ParamterMeasureState>("measure", this));    // 系统参数辨识
        register_fsm(std::make_unique<InertialHoldState>("inertial_hold", this)); // 基座运动补偿：末端在 world 系保持不动

        set_init_state("idel");
    }

    /**
     * @brief 期望切换到的目标状态名称
     * @note 由外部指令设置，各状态的 check_switch() 读取此值决定是否切换。
     *       该成员已上移到基类 @ref FSMFactory，以便失败路径能在工厂内直接请求切换，
     *       不再依赖状态自身「清理 + 返回 true」来触发。此处仅作说明，不再重复声明。
     * @see FSMFactory::exp_state_name
     * @see FSM::check_switch()
     */

    /**
     * @brief 运动学/动力学求解器共享指针
     * @note 由模型对象和任务空间映射对象构造
     * @see ArmSolve
     */
    std::shared_ptr<ArmSolve> arm_solve_;

    /**
     * @brief 机器人模型共享指针
     * @note 基于 Pinocchio 的 URDF 模型，提供正逆运动学和逆动力学
     * @see ModelFromURDF
     */
    std::shared_ptr<ModelBase> model_;

    /**
     * @brief 任务空间映射共享指针
     * @note 6 自由度笛卡尔空间与关节空间的映射
     * @see Default6DofTaskSpaceMapping
     */
    std::shared_ptr<TaskMapping> task_map_;

    /// 当前任务空间维度，取自 task_map_->task_dim()。
    std::size_t task_dof_{6};

    /**
     * @brief 当前关节状态数组
     * @note 由硬件接口或仿真器更新，包含位置、速度、力矩等信息
     * @see robot_msgs::msg::MotorState
     */
    std::vector<robot_msgs::msg::MotorState> state_;

    /**
     * @brief 当前关节加速度缓存（只读）
     * @note 由 ArmController::update() 从 state interface 的 acceleration 读到；
     *       MuJoCo 仿真里是真实 qacc，实机若不上报则恒为 0。
     *       参数辨识用它替代"对记录速度二次求导"（docs/bugs.md O8）。
     * @see ArmController::update
     * @see ParamterMeasureState
     */
    std::vector<double> state_acceleration_;

    /**
     * @brief 当前关节指令数组
     * @note 由各状态的 run() 方法写入，最终下发到硬件或仿真器
     * @see robot_msgs::msg::MotorCmd
     */
    std::vector<robot_msgs::msg::MotorCmd> command_;

    /**
     * @brief 基座加速度前馈的独立通道（idel）
     *
     * command_.torque 仍然只装重力前馈/轨迹前馈，走原有的 torque_slew_rate 限速；
     * base_ff_torque_ 单独装基座加速度前馈，控制器出口对它单独斜坡、绕过限速器，
     * 最后与慢通道相加并做逐关节幅值 clamp。分成两条通道是为了避免 300 N·m/s 的
     * 限速把几赫兹的前馈削成三角波并引入相移。
     *
     * 尺寸在 ArmController::on_configure() 按关节数分配；状态在 run() 中只写已有元素。
     */
    std::vector<float> base_ff_torque_;
    /// 本周期前馈是否可用（首帧未到/超时/状态切换时为 false，控制器出口据此斜坡回零）
    std::atomic<bool> base_ff_active_{false};

    /**
     * @brief 基座前馈通道来源
     *
     * 出口按通道选择斜坡参数与状态：`kIdle` 走 idel_ff_transition_ramp_s（进出平滑），
     * `kMotion` 走 base_ff_motion_ramp_s（默认 0 = 直通）。用枚举而不是状态名判断，
     * 是因为状态名一变（运动态也要用快通道）力馈就会被静默丢弃且没有任何日志。
     */
    enum class BaseFfChannel : int {
        kNone   = 0,
        kIdle   = 1,
        kMotion = 2,
    };

    /// 本拍生效的通道；由各状态在写指令时置位，控制器出口只读
    std::atomic<int> base_ff_channel_{static_cast<int>(BaseFfChannel::kNone)};

    /// apply_safe_hold_and_idel() 置位；IDELState::enter() 消费后清零
    std::atomic<bool> pending_safe_idel_entry{false};

    /**
     * @brief 基座状态的单一订阅源
     *
     * inertial_hold / idel / cart_traj 以及控制器出口的运动态前馈都从这里取数：
     * 一次订阅、同一帧样本，避免三个状态在同一拍看到不同时刻的基座位姿。
     */
    std::shared_ptr<arm_controller::BaseMotionProvider> base_motion_;

    /// 逐关节出口饱和计数（控制拍数，控制器实时线程累加、诊断定时器读取）
    std::array<std::atomic<uint32_t>, 8> base_ff_saturation_count_{};

    /**
     * @brief 一次性力矩脉冲自检请求（docs/bugs/O21）
     *
     * 用途：给指定关节叠加一个**已知符号**的短力矩，看实测关节角往哪边走——
     * 用于确认下行力矩前馈的符号（RNEA 在 joint2 上与 MCU 上报的出力反号，
     * 而标定文件自述该关节符号待确认）。
     *
     * 写入方是参数服务线程（@c ArmController::param_cb_），读取方是控制周期的实时线程
     * （@c IDELState::run ），因此用原子量：实时线程不做参数查询（实时约束）。
     * 安全约束见 @c IDELState::update_test_torque_pulse 与参数回调的校验：
     * 仅在 @c idel 生效、|value| ≤ 5 N·m、duration ≤ 0.5 s、请求 30 s 未消费即作废。
     */
    struct TestTorqueRequest {
        std::atomic<int> joint{0};         ///< 1..joint_count；0 = 没有请求
        std::atomic<double> value{0.0};    ///< 叠加力矩（N·m，URDF 符号）
        std::atomic<double> duration{0.0}; ///< 持续时长（秒）
        std::atomic<int64_t> armed_ns{0};  ///< 请求写入时刻（纳秒），用于过期判定
    };
    TestTorqueRequest test_torque; ///< 力矩脉冲自检请求（默认关闭）

    /**
     * @brief ROS 2 生命周期节点共享指针
     * @note 用于参数加载、话题订阅和日志输出
     */
    rclcpp_lifecycle::LifecycleNode::SharedPtr node_;

private:
};
