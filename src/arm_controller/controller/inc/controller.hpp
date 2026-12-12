/**
 * @file controller.hpp
 * @brief 机械臂 ros2_control 控制器 @ref arm_controller::ArmController 的类声明
 *
 * 声明 @ref arm_controller::ArmController，它是连接 ros2_control 控制器框架与
 * 机械臂有限状态机 @ref FSMArmControlFactory 的上层控制器：由控制器框架驱动其
 * 生命周期回调与实时更新回调，内部再委托状态机完成具体控制逻辑。
 *
 * 本头文件仅包含类声明，各回调的具体实现见 controller.cpp。
 *
 * @author lyz
 * @date 2026-09-29
 * @version 0.0.0
 *
 * @ingroup arm_controller_control
 * @see ArmController
 * @see controller.cpp
 * @see FSMArmControlFactory
 */

#pragma once


#include <controller_interface/controller_interface.hpp>
#include <memory>
#include <rclcpp/rclcpp.hpp>
#include <rclcpp/publisher.hpp>
#include <rclcpp/subscription.hpp>
#include <rclcpp/time.hpp>
#include <rclcpp/timer.hpp>
#include <sensor_msgs/msg/joint_state.hpp>
#include <std_msgs/msg/string.hpp>
#include <../arm/arm_fsm_factory.hpp>
#include <../arm/arm_fsm.hpp>
#include <cstddef>
#include <cstdint>
#include <mutex>
#include <string>
#include <unordered_map>
#include <vector>
#include <controller_interface/controller_interface_base.hpp>

/**
 * @namespace arm_controller
 * @brief 机械臂控制核心命名空间
 *
 * 汇聚 ros2_control 控制器插件、仿真 PID 控制器、实机硬件接口以及机械臂 FSM 工厂等实现。
 */
namespace arm_controller {

class SolveIkService;

/**
 * @class ArmController
 * @brief 机械臂 ros2_control 控制器插件
 *
 * 继承自 @c controller_interface::ControllerInterface，作为 controller_manager
 * 统一管理的标准控制器插件运行。其主要职责：
 * -# 在 @ref ArmController::on_init() 中加载关节列表、URDF 与阻抗参数，
 *    并构造状态机工厂 @ref FSMArmControlFactory；
 * -# 在 @ref ArmController::update() 实时回调中读取硬件反馈、驱动状态机并下发关节命令；
 * -# 通过 @ref ArmController::command_interface_configuration() 与
 *    @ref ArmController::state_interface_configuration() 声明所需的命令/状态接口。
 *
 * 控制器以插件名 @c arm_controller/ArmController 通过 pluginlib 导出，
 * 由控制配置 YAML 引用。
 *
 * @note 接口布局：每关节 3 个状态接口（position/velocity/effort），
 *       6 个命令接口（position/velocity/effort/kp/kd/ki）。
 * @warning @ref ArmController::update() 运行于实时控制线程，其实现中禁止读取 ROS 参数、
 *          禁止动态内存分配与阻塞操作。
 * @see controller_interface::ControllerInterface
 * @see FSMArmControlFactory
 * @see controller.cpp
 */
class ArmController : public controller_interface::ControllerInterface {
public:
    /**
     * @brief 构造函数
     *
     * 仅执行默认初始化，不读取 ROS 参数、不申请系统资源。
     *
     * @note 参数加载、URDF 解析与状态机工厂创建均在 @ref ArmController::on_init() 中完成。
     * @see ArmController::on_init
     */
    ArmController();

    /**
     * @brief 生命周期初始化回调
     *
     * 在 configure 之前由 controller_manager 调用一次，完成参数声明与读取、
     * URDF 路径解析、状态机工厂构造以及参数在线更新回调的注册。
     *
     * @return 初始化结果
     * @retval SUCCESS 初始化成功
     * @retval ERROR   URDF 定位失败或状态机工厂构造失败
     *
     * @note 内部对异常进行了捕获并转换为返回码，不向调用方抛出异常。
     * @warning 仅当本回调返回 @c SUCCESS 后，控制器才会继续进入后续生命周期。
     * @see ArmController::on_configure
     */
    controller_interface::CallbackReturn on_init() override;

    /**
     * @brief 生命周期配置回调
     *
     * 依据已确定的关节数量预分配状态机的状态缓存与命令缓存。
     *
     * @param previous_state 进入本生命周期状态前的状态，本实现未使用。
     * @return 配置结果，始终返回 @c SUCCESS
     *
     * @note 该阶段是实时更新路径以外允许分配内存的时机，@c resize 之后缓冲容量固定。
     * @see ArmController::on_activate
     */
    controller_interface::CallbackReturn on_configure(const rclcpp_lifecycle::State& previous_state) override;

    /**
     * @brief 生命周期激活回调
     *
     * 控制器开始周期执行前调用，用当前硬件位置初始化命令缓存，避免上电位置跳变。
     *
     * @param previous_state 进入本生命周期状态前的状态，本实现未使用。
     * @return 激活结果，始终返回 @c SUCCESS
     *
     * @note 速度、力矩与积分项被清零，并使用缓存的默认 kp/kd。
     * @see ArmController::update
     */
    controller_interface::CallbackReturn on_activate(const rclcpp_lifecycle::State& previous_state) override;

    /**
     * @brief 生命周期停用回调
     *
     * 控制器停止周期执行时调用，本实现不释放资源。
     *
     * @param previous_state 进入本生命周期状态前的状态，本实现未使用。
     * @return 始终返回 @c SUCCESS
     */
    controller_interface::CallbackReturn on_deactivate(const rclcpp_lifecycle::State& previous_state) override;

    /**
     * @brief 实时周期更新回调
     *
     * 每个控制周期读取硬件反馈、推进状态机，并下发关节命令。
     *
     * @param time   当前 ROS 时间戳，用于状态机内的时间相关逻辑。
     * @param period 距上一次更新的周期时长，用于力矩前馈的斜率限制（O19）。
     * @return 控制器执行结果
     * @retval OK    本周期正常，命令已下发
     * @retval ERROR 状态机运行失败，已下发安全保持命令
     *
     * @warning 本回调运行于实时控制线程，实现中禁止读取 ROS 参数、动态内存分配与阻塞操作。
     * @see FSMArmControlFactory::run
     */
    controller_interface::return_type update(const rclcpp::Time& time, const rclcpp::Duration& period) override;

    /**
     * @brief 声明控制器所需的命令接口
     *
     * 为每个关节声明位置、速度、力矩与阻抗增益等命令接口。
     *
     * @return @c INDIVIDUAL 类型的命令接口配置
     * @note 每个关节依次声明 position/velocity/effort/kp/kd/ki 六个命令接口。
     * @see ArmController::state_interface_configuration
     */
    controller_interface::InterfaceConfiguration command_interface_configuration() const override;

    /**
     * @brief 声明控制器所需的硬件状态接口
     *
     * 为每个关节声明位置、速度、力矩状态接口。
     *
     * @return @c INDIVIDUAL 类型的状态接口配置
     * @note 每个关节依次声明 position/velocity/effort 三个状态接口。
     * @see ArmController::command_interface_configuration
     */
    controller_interface::InterfaceConfiguration state_interface_configuration() const override;

private:
    /// 每关节在 ros2_control 中注册的命令接口数：position/velocity/effort/kp/kd/ki。
    static constexpr std::size_t kCommandInterfacesPerJoint = 6;

    /**
     * @brief 把状态机当前实际所处的状态名对外发布（话题 + 参数）
     *
     * 由 @ref ArmController::state_timer_ 周期调用，仅在状态发生变化时发布一次。
     * 话题 @c ~/state（@c std_msgs::msg::String，transient_local）便于外部直接
     * @c ros2 topic echo --once 观察；参数 @c current_state 便于
     * @c ros2 param get /arm_controller current_state。
     *
     * @note 该函数运行在 wall timer 回调（非实时线程）中：@c set_parameter() 是
     *       本地同步调用，不会与参数服务产生往返等待；但仍禁止放到 @ref ArmController::update()。
     */
    void publish_current_state();

    /**
     * @brief 把本周期最终写入命令接口的关节命令拷进快照（实时线程调用）
     *
     * 上位机下发给下位机的关节命令只存在于 ros2_control 的 command interface 里，
     * 没有任何 ROS 话题可以录；为了让 rosbag 能与 @c /joint_states 一起录到命令侧，
     * 这里把写进接口的 position/velocity/effort 拷进 @ref joint_command_snapshot_，
     * 再由非实时定时器发布成 @c ~/joint_command。
     *
     * @param time 本控制周期的时间戳，作为快照的时间基准（与 @c /joint_states 同一时钟）。
     *
     * @note 只在拿到快照锁时写入，拿不到就丢弃本周期（定时器正在读旧快照），
     *       因此实时线程既不阻塞也不等待。
     * @warning 运行于实时控制线程，只做定长拷贝，禁止分配与阻塞。
     */
    void cache_joint_command_snapshot(const rclcpp::Time& time);

    /**
     * @brief 计算运动态的基座加速度力矩前馈（实时线程）
     *
     * 由控制器统一计算而不是让每个状态各写一份：`joint_traj` / `cart_traj` /
     * `servo` / `admittance` 都能自动获得，新增状态只要加进白名单。
     * 结果写进工厂的独立通道 `base_ff_torque_` 并置 `base_ff_channel_ = kMotion`；
     * 基座状态不可用时清零并置 `kNone`（不会覆盖 `idel` 的 `kIdle`）。
     *
     * @note 只写独立通道，`command_.torque`（慢通道）保持不变。
     */
    void update_motion_base_feedforward(const rclcpp::Time& time);

    /**
     * @brief 把快照发布成 @c ~/joint_command（@c sensor_msgs::msg::JointState）
     *
     * 由 @ref joint_command_timer_ 以 100 Hz（实机 MCU 下行帧同频）调用：
     * @c position / @c velocity / @c effort 分别是本周期下发的关节位置、速度与力矩前馈，
     * @c name 与 @c /joint_states 完全一致，便于两路数据按关节名直接对比。
     *
     * @note 运行在 wall timer 回调（非实时线程）中，可以加锁与做 ROS 通信。
     * @note kp/kd/ki 不在 @c JointState 里，命令增益需要看 YAML；
     *       实机固件本来也不接收阻抗增益。
     */
    void publish_joint_command();

    /**
     * @brief 对单个关节的力矩前馈做斜率限制（实时线程调用）
     *
     * 保持路径与轨迹路径的力矩来源完全不同（保持是重力前馈，轨迹是完整 RNEA），
     * 两者交接时实机看到的是「0 ↔ 数十 N·m」的单帧阶跃；固件把这路力矩直接叠加到
     * 速度环输出上，没有限幅也没有斜坡。这里把真正写进 effort 接口的值按
     * @c torque_slew_rate 限速，使任何状态切换处的力矩都连续（O19）。
     *
     * @param index  关节下标
     * @param target 本周期状态机算出的力矩目标（N·m）
     * @param dt     控制周期（秒）；<= 0 表示本周期不做限速，直接跟随并记录
     * @return 实际应写进 effort 接口的值
     * @note @ref last_effort_ 无论是否限速都更新为实际写出的值，因此进出豁免状态
     *       （measure / teach_pendant）时不会留下一段待补偿的差值。
     */
    double limit_effort_slew(std::size_t index, double target, double dt);

    /**
     * @brief 故障兜底：锁定当前实测位置并请求切回 idel
     *
     * 当出现关节越限、或状态机报告可恢复故障（@c RunResult::Recoverable）/
     * 结构损坏（@c RunResult::Fatal）时调用：
     * -# 把每个关节的命令接口写成「位置 = 当前实测值，速度/力矩/积分项 = 0，
     *    kp/kd = 默认增益」，使机械臂原地保持而不是失去力矩；
     * -# 把状态机的期望状态置为 @c idel，下一周期由状态机完成切换。
     *
     * @param reason 故障原因（字符串字面量），仅用于限流日志
     * @param dt     控制周期（秒），传给力矩斜率限制
     *
     * @note 这是控制器内**唯一**的故障裁决点：状态只需 @c return false 报告失败，
     *       不需要自己写保持命令或修改期望状态，从而杜绝「新增状态忘记兜底」。
     * @warning 运行于实时控制线程，仅做标量运算与接口写入，禁止分配与阻塞。
     * @see ArmController::update
     */
    void apply_safe_hold_and_idel(const char* reason, double dt);

    /**
     * @brief 查找第一个越出模型限位的关节
     *
     * 容差见实现中的 @c kJointLimitFaultSlack：实测值可能因柔性、噪声、仿真的软约束
     * 略微超出限位，只有超出该容差才算越限。
     *
     * @return 越限关节的下标；无越限时返回 -1
     * @note 运行于实时控制线程，只读缓存、无分配。
     */
    int first_joint_limit_violation() const;

    /// 参数在线更新回调句柄，持有它以保证回调在控制器存活期间始终有效
    rclcpp_lifecycle::LifecycleNode::OnSetParametersCallbackHandle::SharedPtr param_cb_;

    /// 状态机工厂共享指针，持有机器人模型、求解器并承载各控制状态
    std::shared_ptr<FSMArmControlFactory> fsm_factory;
    /**
     * @brief 对外 SolveIK 服务
     *
     * 使用独立的模型/映射/求解器实例，运行在节点服务线程，不进入 500 Hz 实时回路；
     * 构造失败只告警，不影响控制器本身。
     */
    std::shared_ptr<SolveIkService> solve_ik_service_;
    /**
     * @brief 是否在实机模式下运行
     *
     * 来自 controller YAML 的 @c real_mode。实机上末端回转关节没有电机（joint6
     * 机械锁死），且 MCU 不接收阻抗增益、不上报加速度，因此 @c teach_pendant 与
     * @c measure 两个状态物理上不成立，请求切入时直接拒绝并报错。
     */
    bool real_mode_{false};
    /// 关节名称列表，决定命令/状态接口的数量与命名
    std::vector<std::string> joints_name;
    /// 命令接口名称前缀，为空时命令接口直接使用关节名
    std::string command_interface_prefix_;
    /**
     * @brief 各关节默认阻抗增益
     * @note 依次为位置增益 @c default_kp 与速度增益 @c default_kd，
     *       均在 @ref ArmController::on_init() 中按关节数对齐并缓存，
     *       供 @ref ArmController::on_activate() 与安全保护逻辑使用。
     */
    std::vector<float> default_kp,default_kd;
    /**
     * @brief 力矩前馈的斜率限制（N·m/s，O19）
     *
     * 来自 controller YAML 的 @c torque_slew_rate，构造阶段读取一次（改 YAML 必须重启，
     * 见 C6）。<= 0 表示关闭。实机 100 Hz 下 300 N·m/s 意味着 21 N·m 的阶跃用 7 帧
     * （约 70 ms）走完，固件的速度环看不到阶跃。
     *
     * @note @c measure / @c teach_pendant 两个状态自己产生前馈（激励轨迹、示教重力项），
     *       限速会改写它们真正下发的力矩，因此这两个状态跳过限速。
     */
    double torque_slew_rate_{300.0};
    /// 上一周期实际写进 effort 接口的值（on_configure 按关节数定容）
    std::vector<double> last_effort_;

    /**
     * @brief idel 基座前馈的出口限幅比例（相对 URDF effort）
     *
     * 来自 controller YAML 的 @c idel_ff_torque_limit，构造阶段夹到 [0, 1]。
     * 出口对「重力/轨迹前馈 + 基座加速度前馈」逐关节 clamp，并累计饱和拍数。
     */
    double base_ff_torque_limit_{1.0};
    /**
     * @brief 基座前馈通道的一阶斜坡时间常数（秒），来自 @c idel_ff_transition_ramp_s
     * @note 实际滤波系数 alpha = 1 - exp(-dt / (tau/3))，3τ 约等于参数值；0 = 直接跟随。
     */
    double base_ff_transition_ramp_s_{0.1};
    /// 基座前馈通道的斜坡状态（on_configure 定容），绕过 torque_slew_rate
    std::vector<double> base_ff_ramped_;

    /**
     * @brief 运动态（joint_traj / cart_traj / servo / admittance）的基座加速度前馈
     *
     * 与 idel 基座前馈分开一条通道：
     * - 开关、增益、掩码各自独立：idel 的 1.5 / [2,3,4] 是折叠位形下的经验值，
     *   轨迹态位形大范围变化，直接复用没有依据；
     * - 斜坡时间常数独立：idel 需要进出平滑（0.1 s），运动态要覆盖 2–12 Hz 抖动，
     *   必须直通（默认 0），否则一阶滤波在 4 Hz 模态处会带来约 −40° 相移。
     */
    bool base_ff_motion_enable_{false};
    double base_ff_motion_gain_{1.0};
    std::vector<char> base_ff_motion_mask_;
    double base_ff_motion_ramp_s_{0.0};
    /// 运动态前馈通道的斜坡状态（on_configure 定容），与 base_ff_ramped_ 平行
    std::vector<double> base_ff_motion_ramped_;
    /// 运动态前馈输出缓冲（实时线程复用，避免每拍分配）
    std::vector<double> base_ff_motion_torque_;
    /// 基座状态超时（ns），与 idel 基座前馈共用 base_state_timeout
    int64_t base_state_timeout_ns_{100'000'000};
    /// 运动态外推上限（ns），参数 base_comp_extrapolation_s
    int64_t base_comp_extrapolation_ns_{5'000'000};
    /// 运动态前馈的关节角输入与力矩输出（Eigen 缓冲，on_configure 定容）
    Eigen::VectorXd motion_ff_state_;
    Eigen::VectorXd motion_ff_torque_;
    /// 运动态前馈用的最近一帧基座样本（锁竞争时沿用）
    arm_controller::BaseMotionSample last_base_;

    /// 逐关节出口力矩上限（on_configure 由 URDF effort × idel_ff_torque_limit 得到）
    std::vector<double> effort_limit_;
    /// 状态机实际状态名的话题发布器（~/state，transient_local）
    rclcpp::Publisher<std_msgs::msg::String>::SharedPtr state_pub_;
    /// 状态发布用的 wall timer，运行在非实时线程
    rclcpp::TimerBase::SharedPtr state_timer_;
    /// 上一次已发布的状态名，用于只在状态变化时发布
    std::string published_state_name_;

    /**
     * @brief 关节命令快照：update() 写、wall timer 读
     *
     * 三组向量在 @ref ArmController::on_configure() 里按关节数一次性分配，之后只做逐元素
     * 赋值，保证实时路径零分配。@c stamp_ns 取控制周期的时间戳（ns），使
     * @c ~/joint_command 与 @c /joint_states 用同一时钟对齐。
     */
    struct JointCommandSnapshot {
        std::vector<double> position;  ///< 各关节位置命令（rad）
        std::vector<double> velocity;  ///< 各关节速度命令（rad/s）
        std::vector<double> effort;    ///< 各关节力矩前馈（N·m）
        int64_t stamp_ns{0};           ///< 快照所属控制周期的时间戳（ns）
        bool valid{false};             ///< 至少成功写入过一次
    };

    /// 命令快照本体；写侧实时线程 try_lock，读侧定时器 lock_guard
    JointCommandSnapshot joint_command_snapshot_;
    /// 保护 @ref joint_command_snapshot_ 的互斥量（实时线程只 try_lock，永不等待）
    std::mutex joint_command_mutex_;
    /// 预分配的发布消息，定时器回调里不再分配内存
    sensor_msgs::msg::JointState joint_command_msg_;
    /// 关节命令话题发布器（~/joint_command）
    rclcpp::Publisher<sensor_msgs::msg::JointState>::SharedPtr joint_command_pub_;
    /// 关节命令发布用的 wall timer，运行在非实时线程
    rclcpp::TimerBase::SharedPtr joint_command_timer_;
};

}  // namespace arm_controller
