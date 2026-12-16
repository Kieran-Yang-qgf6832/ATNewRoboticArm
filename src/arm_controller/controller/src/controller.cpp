/**
 * @defgroup arm_controller_control 机械臂控制器
 * @brief 机械臂 ros2_control 控制器与硬件接口插件的文档分组。
 *
 * 该分组汇集 @c arm_controller 功能包中与 ros2_control 集成相关的实现，
 * 包括上层控制器 @ref arm_controller::ArmController、链式 PID 控制器
 * @c arm_controller::SimPidController 以及实机硬件接口 @c arm_controller::ArmRealInterfaces。
 */

/**
 * @file controller.cpp
 * @brief 机械臂 ros2_control 控制器 @ref arm_controller::ArmController 的实现
 *
 * 本文件实现 @ref arm_controller::ArmController 的生命周期回调、实时更新循环，
 * 以及命令接口与状态接口的声明逻辑。控制器在初始化阶段读取关节列表与阻抗参数，
 * 并构造状态机工厂 @ref FSMArmControlFactory；在实时回调 @ref ArmController::update()
 * 中把硬件反馈送入状态机，再把状态机计算得到的位置/速度/力矩/kp/kd/ki 写入命令接口。
 *
 * 控制器通过 pluginlib 以 @c arm_controller/ArmController 的名称导出，
 * 在 controller_manager 中按如下方式加载：
 * @code{.yaml}
 * controller_manager:
 *   ros__parameters:
 *     arm_controller:
 *       type: arm_controller/ArmController
 * @endcode
 *
 * @author lyz
 * @date 2026-09-29
 * @version 0.0.0
 *
 * @ingroup arm_controller_control
 * @see ArmController
 * @see controller.hpp
 * @see FSMArmControlFactory
 * @see arm_fsm.hpp
 */

#include "../inc/controller.hpp"
#include "solve_ik_service.hpp"
#include "log_throttle.hpp"

#include <controller_interface/controller_interface.hpp>
#include <filesystem>
#include <fstream>
#include <memory>
#include <pluginlib/class_list_macros.hpp>
#include <rcl_interfaces/msg/set_parameters_result.hpp>
#include <robot_msgs/contracts.hpp>
#include <std_msgs/msg/string.hpp>

#include <pinocchio/multibody/model.hpp>
#include <pinocchio/parsers/urdf.hpp>

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>
#include <limits>
#include <string>
#include <vector>

/**
 * @namespace arm_controller
 * @brief 机械臂控制核心命名空间
 *
 * 汇聚 ros2_control 控制器插件、仿真 PID 控制器、实机硬件接口以及机械臂 FSM 工厂等实现。
 * 本文件定义的 @ref arm_controller::ArmController 作为上层控制器，
 * 负责把硬件状态送入状态机并下发关节命令。
 */
namespace arm_controller {

/**
 * @brief 关节越限判定的容差（弧度）
 *
 * 实测关节角可能因连杆柔性、传感器噪声、仿真的软约束而略微超出 URDF 限位
 * （实测约 0.003 rad）。只有超出该容差才判为真正的越限故障，避免误报。
 */
constexpr double kJointLimitFaultSlack = 0.05;

namespace {

/// 实机模式下不可用的状态：teach 依赖「kp = 0 + 纯阻尼」，而 MCU 只跑自己的位置环；
/// measure 需要关节加速度与 joint6 激励，而 MCU 既不上报加速度、joint6 也没有电机；
/// inertial_hold 的全部输入来自仿真侧基座驱动插件发出的基座状态话题，
/// 实机上不存在（后续接 IMU/底盘 CAN 时再单独放开）。
bool state_unavailable_on_real(const std::string& state_name) {
    return state_name == "teach_pendant" || state_name == "measure" || state_name == "inertial_hold";
}

/// 自己产生力矩前馈、不能被斜率限制改写的状态（O19）：
/// - measure 的激励轨迹是 10 s 周期 3 次谐波，力矩变化率可到 100 N·m/s 以上，
///   被削就等于计划轨迹与实际下发不再是同一条，辨识数据与碰撞/离地约束都失效；
/// - teach_pendant 的力矩就是「重力补偿 + 阻尼」本身，削它等于削手感；
/// - idel 的 gravity + test_torque 是显式保持/自检力矩，短脉冲不能被 slew 削。
bool state_owns_torque_feedforward(const std::string& state_name) {
    return state_name == "teach_pendant" || state_name == "measure" || state_name == "idel";
}

/// 接受「运动态基座加速度前馈」的状态（白名单）。
///
/// 用白名单而不是黑名单：`idel` 有自己的一套（掩码/增益按折叠位形标定，
/// 走 idle 通道），`inertial_hold` 只做运动学位姿补偿、不做力矩前馈，
/// `idel`/`reset`/`teach_pendant`/`measure` 各有自己的力矩语义（握持/示教/激励），
/// 叠加基座前馈会改变它们的语义。多路点（joint_waypoints / cart_waypoints）落在
/// `joint_traj` / `cart_traj` 状态内部，自动被覆盖。
bool state_accepts_motion_ff(const std::string& state_name) {
    return state_name == "joint_traj" || state_name == "cart_traj" || state_name == "servo"
           || state_name == "admittance";
}

/// 解析 payload 参数：[mass, lx, ly, lz, ox, oy, oz, yaw]；空数组 = 无负载。
bool parse_payload_parameter(const std::vector<double>& values, PayloadParams* payload, std::string* reason) {
    if (payload == nullptr) {
        return false;
    }
    *payload = PayloadParams{};
    if (values.empty()) {
        return true;
    }
    if (values.size() != 8) {
        if (reason != nullptr) {
            *reason = "payload must contain 8 values [mass, lx, ly, lz, ox, oy, oz, yaw]";
        }
        return false;
    }
    for (const double value : values) {
        if (!std::isfinite(value)) {
            if (reason != nullptr) {
                *reason = "payload contains a non-finite value";
            }
            return false;
        }
    }
    if (values[0] < 0.0 || values[0] > 2.0) {
        if (reason != nullptr) {
            *reason = "payload mass must be within [0, 2] kg";
        }
        return false;
    }
    if (values[0] == 0.0) {
        return true;
    }
    for (std::size_t i = 1; i <= 3; ++i) {
        if (values[i] < 0.001 || values[i] > 0.5) {
            if (reason != nullptr) {
                *reason = "payload size entries must be within [0.001, 0.5] m";
            }
            return false;
        }
    }
    for (std::size_t i = 4; i <= 6; ++i) {
        if (std::fabs(values[i]) > 0.5) {
            if (reason != nullptr) {
                *reason = "payload offset entries must be within [-0.5, 0.5] m";
            }
            return false;
        }
    }
    payload->mass   = values[0];
    payload->size   = Eigen::Vector3d(values[1], values[2], values[3]);
    payload->offset = Eigen::Vector3d(values[4], values[5], values[6]);
    payload->yaw    = values[7];
    payload->valid  = true;
    return true;
}

} // namespace

/**
 * @brief 构造函数
 *
 * 仅执行默认初始化，不在构造阶段读取 ROS 参数或申请系统资源。
 * 关节列表、机器人模型与状态机工厂统一下沉到生命周期回调
 * @ref ArmController::on_init() 中完成，以符合 ros2_control 的参数声明与错误处理规范。
 *
 * @note 基类 @c controller_interface::ControllerInterface 会被隐式默认构造。
 * @see ArmController::on_init
 */
ArmController::ArmController() {
}




/**
 * @brief 生命周期初始化回调，在 configure 之前由控制器管理器调用一次
 *
 * 完成控制器运行所需的全部非实时初始化工作，顺序如下：
 * -# 声明并注册所有 ROS 参数及其默认值，供 controller YAML/命令行覆盖；
 * -# 读取 @c joints 与 @c command_interface_prefix 这两个初始化后不可修改的参数；
 * -# 解析 URDF 路径：必须由 launch 注入，为空即初始化失败；
 * -# 构造状态机工厂 @ref FSMArmControlFactory，加载模型并注册全部控制状态；
 * -# 注册参数在线更新回调 @ref param_cb_，对可热更新参数做合法性校验；
 * -# 读取并缓存默认阻抗增益 @c default_kp / @c default_kd（不足部分补 0）；
 * -# 读取 @c exp_state 并写入状态机工厂的期望目标状态；
 * -# 创建状态可观测性出口：话题 @c ~/state 与参数 @c current_state，
 *    由 500 ms wall timer（非实时线程）发布状态机**实际**所处的状态。
 *
 * @return 初始化结果：
 * @retval SUCCESS 初始化成功，控制器可继续进入 configure；
 * @retval ERROR   URDF 定位失败或状态机工厂构造失败。
 *
 * @note 本函数内部捕获 @ref FSMArmControlFactory 构造抛出的 @c std::exception，
 *       记录错误日志后返回 @c ERROR，不向调用方传播异常。
 * @note 参数回调先校验整批参数，只有全部通过才提交运行态写入；未知状态的
 *       idel 安全回退除外，它必须立即生效。
 * @warning @c joints 与 @c command_interface_prefix 初始化完成后禁止修改，
 *          否则会与已建立的接口配置不一致，因此回调中直接拒绝其变更。
 * @see ArmController::on_configure
 * @see FSMArmControlFactory
 * @see ArmController::update
 */
controller_interface::CallbackReturn ArmController::on_init() {
    auto node = get_node();

    // 注册全部可配置参数：以默认值作为兜底，可被 controller YAML 覆盖。
    auto_declare<std::vector<double>>("default_kp", {});
    auto_declare<std::vector<double>>("default_kd", {});
    auto_declare<std::vector<double>>("reset_joint_pos", {});
    auto_declare<double>("reset_duration", 3.0);
    auto_declare<double>("reset_tolerance", 0.01);
    auto_declare<double>("reset_settle", 2.0);
    // reset / idel 的重力前馈补偿（docs/bugs.md O6）。
    // 必须在此声明：本控制器只读取已声明的参数，YAML 里未声明的键会被静默忽略，
    // 取到的是这里的默认值——写错参数名不会有任何提示。
    auto_declare<bool>("gravity_compensation", true);
    // 重力前馈缩放（0~1）。仿真默认 1.0 保持原行为；实机首启用小值逐步确认方向。
    auto_declare<double>("gravity_compensation_scale", 1.0);
    // 末端负载：8 项 [mass, lx, ly, lz, ox, oy, oz, yaw]；空数组 = 无负载。
    // 任务层在 tool.suck 成功后用 set_parameters 下发，release 成功后清空。
    auto_declare<std::vector<double>>("payload", {});
    // 力矩前馈的斜率限制（N·m/s，O19）：0 = 关闭。保持路径与轨迹路径的力矩来源完全不同，
    // 交接处实机会看到 0 ↔ 数十 N·m 的单帧阶跃，固件又把这路力矩直接叠到速度环输出上。
    auto_declare<double>("torque_slew_rate", 300.0);
    // 一次性力矩脉冲自检（docs/bugs/O21）：给指定关节叠加一个已知符号的短力矩，
    // 用实测关节角往哪边走来判断下行力矩前馈的符号（RNEA 在 joint2 上与 MCU 上报的
    // 出力反号，标定文件也自述该关节符号待确认）。
    // 默认关闭（joint = 0）；只在 idel 状态生效，|value| <= 5 N·m、duration <= 0.5 s，
    // 到点自动归零，请求 30 s 未被消费即作废。参数由 param_cb_ 写进工厂的原子量，
    // 实时线程不做参数查询。
    auto_declare<int>("test_torque_joint", 0);
    auto_declare<double>("test_torque_value", 0.0);
    auto_declare<double>("test_torque_duration", 0.0);
    auto_declare<double>("measure_trajectory_period", 10.0);
    auto_declare<double>("measure_move_to_start_duration", 3.0);
    auto_declare<int>("measure_trajectory_repeat_cnt", 1);
    auto_declare<std::string>("measure_csv_file_path", "measured_for_identification.csv");
    auto_declare<double>("measure_record_sample_rate", 500.0);
    // 激励轨迹的 CMA-ES 随机种子（docs/bugs.md O10）：0 = 每次用当前时间（不可复现，
    // 保持旧行为），非 0 = 固定，同一 URDF 必然生成同一条激励轨迹。实际使用的种子
    // 会打进日志，可以照抄回来复现某一次测量。
    auto_declare<int64_t>("measure_trajectory_seed", 0);
    auto_declare<std::vector<double>>("admittance_mass", {1.0, 1.0, 1.0, 0.1, 0.1, 0.1});
    auto_declare<std::vector<double>>("admittance_damping", {20.0, 20.0, 20.0, 2.0, 2.0, 2.0});
    auto_declare<std::vector<double>>("admittance_stiffness", {0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
    auto_declare<double>("measure_end_effector_x_lower_limit", -std::numeric_limits<double>::infinity());
    auto_declare<double>("measure_end_effector_x_upper_limit", std::numeric_limits<double>::infinity());
    auto_declare<double>("measure_end_effector_y_lower_limit", -std::numeric_limits<double>::infinity());
    auto_declare<double>("measure_end_effector_y_upper_limit", std::numeric_limits<double>::infinity());
    auto_declare<double>("measure_end_effector_z_lower_limit", -std::numeric_limits<double>::infinity());
    auto_declare<double>("measure_end_effector_z_upper_limit", std::numeric_limits<double>::infinity());
    // 指令力矩可行性：|RNEA 力矩| <= rate * effortLimit。0 = 关闭。
    auto_declare<double>("measure_traj_torque_limit_rate", 0.0);
    // 工具最低点相对末端 frame 原点的偏移（沿 -z，米），地面净空卡在工具最低点上。
    auto_declare<double>("measure_end_effector_tool_offset", 0.0);
    // O12：激励轨迹的碰撞限制。0 = 关闭。
    //   连杆间安全间距：非相邻连杆网格之间的最小距离不得小于该值（米）。
    //   连杆-地面净空：每个连杆网格的最低点必须高于 z = 该值（米）。
    // 注意这两个参数只在 measure 状态生成轨迹时读取（非实时路径），但按 C6 的约定必须在
    // on_init 里 auto_declare，否则 YAML 里写了也会被静默忽略。
    auto_declare<double>("measure_traj_collision_safe_distance", 0.0);
    auto_declare<double>("measure_traj_ground_clearance", 0.0);
    // 惯性空间保持（inertial_hold）：基座运动补偿状态的配置。
    // 增益单独一组：为空时逐项回落 default_kp/kd。末端三个关节的全局增益很软
    // （10/10/1），基座一跑就会明显滞后，而改全局值会让 reset/重力静差等已验证行为重做。
    auto_declare<std::vector<double>>("inertial_hold_kp", {});
    auto_declare<std::vector<double>>("inertial_hold_kd", {});
    // 基座状态话题（robot_msgs/msg/BaseMotionState），由仿真侧基座驱动插件发布。
    auto_declare<std::string>("base_motion_topic", robot_msgs::contracts::kBaseMotionStateTopic);
    // 基座状态超过该时长未更新即冻结关节指令（秒）。
    auto_declare<double>("base_state_timeout", 0.1);
    // 用 v/a 按时间戳外推的最大时长（秒）：超过它不再外推，避免断流时无声发散。
    auto_declare<double>("inertial_hold_max_extrapolation", 0.05);
    // 该状态内单次逆解的迭代上限：热启动下 1~3 次即可收敛，默认 200 次的极端情况会吃满
    // 整个 2 ms 控制周期。
    auto_declare<int>("inertial_hold_ik_iterations", 10);
    // 速度前馈缩放：1 = 正常，0 = 关闭（A/B 用），负值 = 反向（验证符号）。
    auto_declare<double>("inertial_hold_velocity_ff", 1.0);

    // ---- idel_ff（融合进 idel 的基座运动前馈）----
    // 前馈总增益：0 = 关闭（A/B 的基线轮），1 = 正常，负值 = 符号验证。
    auto_declare<double>("idel_ff_gain", 1.0);
    // 参与前馈/串联弹性的关节（1-based），必须与运行时生成的柔性 MJCF 一致。
    auto_declare<std::vector<int64_t>>("idel_ff_joint_mask", {2, 3, 4});
    // 出口逐关节总力矩限幅比例（相对 URDF effort，0~1）；1.0 = 不额外收紧。
    auto_declare<double>("idel_ff_torque_limit", 1.0);
    // 前馈通道进入/退出的斜坡时间常数（秒）：0 = 直接跟随（不推荐）。
    auto_declare<double>("idel_ff_transition_ramp_s", 0.1);
    // 本次运行声明的可补偿共振上限（Hz），仅用于状态诊断与报告。
    auto_declare<double>("idel_ff_max_resonance_hz", 30.0);

    // ---- 运动态基座前馈与世界系位姿补偿 ----
    // 位姿补偿：cart_traj 把笛卡尔目标冻结在 world（进入时快照 T_world_base(0)）。
    // 默认关闭——这是行为变更，需要显式打开。
    auto_declare<bool>("base_comp_enable", false);
    // 运动态力矩前馈：joint_traj / cart_traj / servo / admittance 叠加基座加速度前馈。
    auto_declare<bool>("base_ff_motion_enable", false);
    // 运动态前馈增益与掩码：与 idel_ff 的 1.5 / [2,3,4] 解耦，需单独标定。
    // 掩码为空 = 全部关节参与。
    auto_declare<double>("base_ff_motion_gain", 1.0);
    auto_declare<std::vector<int64_t>>("base_ff_motion_mask", {});
    // 运动态前馈通道斜坡：默认 0（直通）。出口若沿用 hold 的 0.1 s 一阶滤波，
    // 4 Hz 模态处会有约 −40° 相移，2–12 Hz 的抖动补偿会被削成反相激励。
    auto_declare<double>("base_ff_motion_ramp_s", 0.0);
    // 运动态外推上限（秒）：50 ms × 0.15 m/s = 7.5 mm，与 5 mm 验收门槛同级，
    // 因此运动态单独收紧到 5 ms（0.75 mm）。
    auto_declare<double>("base_comp_extrapolation_s", 0.005);
    // 冻结告警/故障阈值（秒）：基座断流时冻结轨迹，超过故障阈值切回 idel。
    auto_declare<double>("base_comp_freeze_warn_s", 0.05);
    auto_declare<double>("base_comp_freeze_fault_s", 1.0);
    // 补偿开启时 cart_traj 的单次 IK 迭代上限（热启动 1~3 次即可收敛；
    // 200 次的极端情况会吃满 2 ms 周期）。进入首拍不受该限制。
    auto_declare<int>("cart_traj_ik_iterations", 10);
    // 任务空间映射由臂型 profile 选择：full_6dof = 完整位姿（仿真）；
    // tool_axis_5d = 位置 3 + 工具指向 2，绕工具轴的滚转不控（实机 joint6 锁死）。
    // 维度不再由裸参数决定，而是取自 task_map_->task_dim()，见下方构造后校验。
    auto_declare<std::string>("task_mapping", "full_6dof");
    // 工具轴：末端工具朝向与末端连杆哪个轴重合，由臂型配置注入；空值由工厂拒绝。
    auto_declare<std::string>("tool_axis", "");
    auto_declare<std::string>("end_effector_frame", "link6");
    // pos_move / box_move 的求解参数。构造阶段读取，改 yaml 必须重启控制器（C6）。
    //   convergence_tolerance：position-only / position-and-axis 的位置**收敛**判据（米），
    //              决定 IK 每拍是否真正更新命令；必须保持紧值，不能拿通过容差代替；
    //   tolerance：位置**通过**容差（米），跑完仍未收敛时允许停在最近可达位姿；
    //   axis_tolerance_deg：position-and-axis 模式下工具 z 轴的**通过**角容差（度），
    //              与位置判据分别检查，避免混合范数把两者绑死；任务层最终验收用同一个值；
    //   axis_converge_tolerance_deg：工具 z 轴的**收敛**角容差（度）。迭代一进入该值就停，
    //              精度优先；跑完仍未达标时再用 axis_tolerance_deg 裁决是否通过。
    //              两档并存是为了让「能对齐的目标精确对齐，只有确实对不齐才落到放宽区间」；
    //   nullspace_weight：零空间「就近」偏好权重，0 = 关闭；
    //   precheck_samples：终点之外再等分采样的中间点数，受实时预算限制（见 arm_fsm.cpp）。
    auto_declare<double>("pos_move_convergence_tolerance", 1e-3);
    auto_declare<double>("pos_move_tolerance", 1e-3);
    auto_declare<double>("pos_move_axis_tolerance_deg", 5.0);
    auto_declare<double>("pos_move_axis_converge_tolerance_deg", 1.0);
    auto_declare<double>("pos_move_nullspace_weight", 0.005);
    auto_declare<int>("pos_move_precheck_samples", 2);
    // SolveIK 服务的工具轴两档容差（度）：通过档默认 5°（六轴 profile 覆盖为 30°），
    // 收敛档默认 1°；与 pos_move_axis_* 语义相同，改 yaml 必须重启控制器（C6）。
    auto_declare<double>("solve_ik_axis_tolerance_deg", 5.0);
    auto_declare<double>("solve_ik_axis_converge_tolerance_deg", 1.0);
    // 多路点 C3 轨迹（WaypointTrajCmd）的每关节速度/加速度/jerk 上限。构造期读取一次，
    // 改 yaml 必须重启控制器（C6）。长度规则：1 = 全部关节广播，= 关节数 = 逐关节，
    // 其它长度退回内部默认值 1 / 2 / 10；速度还会与 URDF 的 upper_joint_vel 逐关节取 min。
    auto_declare<std::vector<double>>("multi_traj_max_vel", {});
    auto_declare<std::vector<double>>("multi_traj_max_acc", {});
    auto_declare<std::vector<double>>("multi_traj_max_jerk", {});
    // 实机模式：置 true 时拒绝 teach_pendant / measure 这两个物理上不成立的状态
    // （MCU 不接收阻抗增益、不上报加速度，joint6 无电机）。
    auto_declare<bool>("real_mode", false);
    // 臂型能力声明（profile 注入），拆成补偿与前馈两位：
    //   base_comp_capable：能否进入 inertial_hold 做位姿补偿（四轴保持 [x,y,z,q4]）；
    //   base_ff_capable ：能否启动力矩前馈（idel 前馈 / 运动态前馈）。四轴的
    //                     base_ff_motion_mask 尚未扫频标定，必须保持 false。
    auto_declare<bool>("base_comp_capable", true);
    auto_declare<bool>("base_ff_capable", false);
    // 位置约束类轨迹（position-only / position-and-axis）与笛卡尔多路点的放行开关。
    // 与 real_mode 解耦：仿真默认 true，实机在 5 轴仿真验收通过后再显式打开。
    // 默认 false 时这两类轨迹在下发任何运动之前被拒绝并回 idel。
    auto_declare<bool>("allow_constrained_traj", false);
    auto_declare<std::vector<std::string>>("joints", {});
    auto_declare<std::string>("urdf_path", "");
    auto_declare<std::string>(robot_msgs::contracts::kExpStateParam, "idel");
    auto_declare<std::string>("command_interface_prefix", "");
    auto_declare<std::string>("current_state", "unknown");

    // 读取初始化后不可修改的接口参数：关节名列表与命令接口命名前缀。
    node->get_parameter<std::vector<std::string>>("joints", joints_name);
    node->get_parameter<std::string>("command_interface_prefix", command_interface_prefix_);

    // URDF 路径必须由 launch 注入：控制器不反向依赖 arm_model 包。
    std::string urdf_path;
    node->get_parameter<std::string>("urdf_path", urdf_path);
    if (urdf_path.empty()) {
        RCLCPP_ERROR(node->get_logger(), "urdf_path must be provided by launch; refusing to initialize");
        return controller_interface::CallbackReturn::ERROR;
    }

    const std::filesystem::path urdf_file(urdf_path);
    std::error_code fs_error;
    if (!std::filesystem::is_regular_file(urdf_file, fs_error) || fs_error) {
        RCLCPP_ERROR(node->get_logger(), "urdf_path '%s' is not a readable regular file: %s",
                     urdf_path.c_str(), fs_error.message().c_str());
        return controller_interface::CallbackReturn::ERROR;
    }
    const std::string extension = urdf_file.extension().string();
    if (extension != ".urdf" && extension != ".xacro") {
        RCLCPP_ERROR(node->get_logger(), "urdf_path '%s' must end with .urdf or .xacro", urdf_path.c_str());
        return controller_interface::CallbackReturn::ERROR;
    }
    std::ifstream urdf_probe(urdf_file);
    if (!urdf_probe.good()) {
        RCLCPP_ERROR(node->get_logger(), "urdf_path '%s' cannot be opened for reading", urdf_path.c_str());
        return controller_interface::CallbackReturn::ERROR;
    }

    // 构造状态机工厂：内部加载 URDF 模型、构建求解器并注册全部控制状态。
    try {
        fsm_factory = std::make_shared<FSMArmControlFactory>(node);
    } catch (const std::exception& error) {
        // 模型加载或状态注册失败会导致实时路径不可用，直接判定初始化失败。
        RCLCPP_ERROR(node->get_logger(), "Failed to initialize arm controller FSM: %s", error.what());
        return controller_interface::CallbackReturn::ERROR;
    }

    {
        std::vector<double> payload_values;
        node->get_parameter("payload", payload_values);
        PayloadParams payload;
        std::string reason;
        if (!parse_payload_parameter(payload_values, &payload, &reason)) {
            RCLCPP_ERROR(node->get_logger(), "invalid payload parameter: %s", reason.c_str());
            return controller_interface::CallbackReturn::ERROR;
        }
        double gravity_scale = 1.0;
        node->get_parameter("gravity_compensation_scale", gravity_scale);
        fsm_factory->payload_state_->set(payload, gravity_scale);
    }

    // 任务空间映射由 profile 决定：full_6dof / tool_axis_5d / xyz_q4 / xz_axis2d。
    // 工厂已在构造时按同一字符串选好映射，这里只做二次校验与日志。
    std::string task_mapping;
    node->get_parameter("task_mapping", task_mapping);
    if (task_mapping != "full_6dof" && task_mapping != "tool_axis_5d" && task_mapping != "xyz_q4"
        && task_mapping != "xz_axis2d") {
        RCLCPP_ERROR(
            node->get_logger(), "task_mapping='%s' 非法，只允许 full_6dof、tool_axis_5d、xyz_q4 或 xz_axis2d。",
            task_mapping.c_str());
        return controller_interface::CallbackReturn::ERROR;
    }

    node->get_parameter("real_mode", real_mode_);
    const bool allow_constrained_traj = node->get_parameter("allow_constrained_traj").as_bool();
    const bool base_comp_capable  = node->get_parameter("base_comp_capable").as_bool();
    const bool base_ff_capable    = node->get_parameter("base_ff_capable").as_bool();
    const bool base_comp_enabled  = node->get_parameter("base_comp_enable").as_bool();
    const bool base_ff_enabled    = node->get_parameter("base_ff_motion_enable").as_bool();
    if (!base_comp_capable && base_comp_enabled) {
        RCLCPP_ERROR(
            node->get_logger(),
            "当前臂型不支持基座运动补偿（base_comp_capable=false），refuse to enable base_comp_enable");
        return controller_interface::CallbackReturn::ERROR;
    }
    if (!base_ff_capable && base_ff_enabled) {
        RCLCPP_ERROR(
            node->get_logger(),
            "当前臂型不支持基座运动力矩前馈（base_ff_capable=false），refuse to enable base_ff_motion_enable");
        return controller_interface::CallbackReturn::ERROR;
    }
    RCLCPP_INFO(
        node->get_logger(), "base_comp_capable=%s (enable=%s), base_ff_capable=%s (enable=%s)",
        base_comp_capable ? "true" : "false", base_comp_enabled ? "true" : "false",
        base_ff_capable ? "true" : "false", base_ff_enabled ? "true" : "false");
    const char* mapping_desc = task_mapping == "tool_axis_5d" ? "位置 + 工具指向，不控滚转"
                               : task_mapping == "xyz_q4"     ? "位置 + joint4 自转角"
                               : task_mapping == "xz_axis2d"  ? "x/z 位置 + tool -x 指向（让出 y）"
                                                              : "完整 6 维位姿";
    RCLCPP_INFO(
        node->get_logger(), "task_mapping=%s, task_dim=%d（%s），real_mode=%s，allow_constrained_traj=%s",
        task_mapping.c_str(), fsm_factory->task_map_->task_dim(), mapping_desc, real_mode_ ? "true" : "false",
        allow_constrained_traj ? "true" : "false (position-constrained trajectories disabled)");

    // 对外逆解服务：独立 ModelFromURDF + TaskMapping + ArmSolve 实例，运行在节点
    // 服务线程。构造失败只告警——控制器实时路径本身不依赖该服务；失败时任务层
    // box_pregrasp 会收到 NOT_AVAILABLE。
    try {
        solve_ik_service_ = std::make_shared<SolveIkService>(
            node, urdf_path, node->get_parameter("end_effector_frame").as_string(), task_mapping,
            node->get_parameter("tool_axis").as_string(),
            node->get_parameter("solve_ik_axis_tolerance_deg").as_double(),
            node->get_parameter("solve_ik_axis_converge_tolerance_deg").as_double());
        RCLCPP_INFO(
            node->get_logger(), "SolveIK service available at %s", solve_ik_service_->service_name().c_str());
    } catch (const std::exception& error) {
        RCLCPP_ERROR(
            node->get_logger(), "failed to start SolveIK service: %s (box_pregrasp will be unavailable)",
            error.what());
    }

    // O19：力矩前馈斜率限制（0 = 关闭）。这里打出生效值——默认为 300 N·m/s 时，
    // 21 N·m 的阶跃在 100 Hz 实机上走 7 帧（约 70 ms），固件看不到阶跃。
    node->get_parameter("torque_slew_rate", torque_slew_rate_);
    RCLCPP_INFO(
        node->get_logger(), "torque_slew_rate=%.1f N·m/s（0 = 关闭；measure / teach_pendant 豁免）", torque_slew_rate_);

    // idel_ff 的出口参数：比例夹到 [0,1]，斜坡时间常数夹到非负。
    node->get_parameter("idel_ff_torque_limit", base_ff_torque_limit_);
    if (!(base_ff_torque_limit_ > 0.0)) {
        // 0/负值按「不额外收紧」处理：若把它当成 0 比例，重力前馈会被 clamp 到 0
        // 导致保持状态直接掉臂，这不是一个合理的逃生值。
        RCLCPP_WARN(node->get_logger(), "idel_ff_torque_limit=%.3f <= 0，按 1.0（不额外收紧）处理", base_ff_torque_limit_);
        base_ff_torque_limit_ = 1.0;
    }
    base_ff_torque_limit_ = std::min(base_ff_torque_limit_, 1.0);
    node->get_parameter("idel_ff_transition_ramp_s", base_ff_transition_ramp_s_);
    if (!(base_ff_transition_ramp_s_ >= 0.0)) {
        base_ff_transition_ramp_s_ = 0.1;
    }
    RCLCPP_INFO(
        node->get_logger(), "idel_ff: torque_limit=%.2f x URDF effort, transition_ramp=%.3f s",
        base_ff_torque_limit_, base_ff_transition_ramp_s_);

    // 运动态基座前馈：默认全关节参与；显式给了 1-based 掩码时只有列出的关节出力。
    node->get_parameter("base_ff_motion_enable", base_ff_motion_enable_);
    node->get_parameter("base_ff_motion_gain", base_ff_motion_gain_);
    node->get_parameter("base_ff_motion_ramp_s", base_ff_motion_ramp_s_);
    if (!(base_ff_motion_ramp_s_ >= 0.0)) {
        base_ff_motion_ramp_s_ = 0.0;
    }
    {
        const std::size_t count = joints_name.size();
        base_ff_motion_mask_.assign(count, 1);
        std::vector<int64_t> indices;
        node->get_parameter("base_ff_motion_mask", indices);
        if (!indices.empty()) {
            std::fill(base_ff_motion_mask_.begin(), base_ff_motion_mask_.end(), 0);
            for (const int64_t index : indices) {
                if (index >= 1 && index <= static_cast<int64_t>(count)) {
                    base_ff_motion_mask_[static_cast<std::size_t>(index - 1)] = 1;
                } else {
                    RCLCPP_WARN(
                        node->get_logger(), "base_ff_motion_mask 含越界关节 %ld（有效范围 1..%zu），已忽略",
                        static_cast<long>(index), count);
                }
            }
        }
    }
    {
        double timeout_seconds = 0.1;
        double extrapolation_s = 0.005;
        node->get_parameter("base_state_timeout", timeout_seconds);
        node->get_parameter("base_comp_extrapolation_s", extrapolation_s);
        base_state_timeout_ns_ =
            static_cast<int64_t>(std::llround(std::max(0.0, timeout_seconds) * 1e9));
        base_comp_extrapolation_ns_ =
            static_cast<int64_t>(std::llround(std::max(0.0, extrapolation_s) * 1e9));
    }
    RCLCPP_INFO(
        node->get_logger(),
        "motion base ff: enable=%s, gain=%.3f, ramp=%.3f s, mask=%s, timeout=%.0f ms, extrapolation=%.1f ms",
        base_ff_motion_enable_ ? "true" : "false", base_ff_motion_gain_, base_ff_motion_ramp_s_,
        base_ff_motion_mask_.empty() ? "<none>" : "<see mask>", static_cast<double>(base_state_timeout_ns_) / 1e6,
        static_cast<double>(base_comp_extrapolation_ns_) / 1e6);

    // 多路点 C3 轨迹的每关节上限：构造期读取一次，改 yaml 必须重启控制器（C6）。
    // 长度规则：1 = 全部关节广播；= 关节数 = 逐关节；其它长度打 ERROR 并退回内部默认值。
    // 速度额外与 URDF 的 upper_joint_vel 逐关节取 min。实际生效值在本行 INFO 里打出来。
    {
        const Eigen::Index dof = fsm_factory->model_ != nullptr ? fsm_factory->model_->dof() : 0;
        const auto resolve     = [&](const char* name, double fallback, bool clamp_to_urdf_velocity) {
            std::vector<double> values;
            node->get_parameter(name, values);
            Eigen::VectorXd result = Eigen::VectorXd::Constant(dof, fallback);
            if (values.empty()) {
                return result;
            } else if (values.size() == 1) {
                result.setConstant(dof, values.front());
            } else if (values.size() == static_cast<std::size_t>(dof)) {
                for (Eigen::Index i = 0; i < dof; ++i) {
                    result(i) = values[static_cast<std::size_t>(i)];
                }
            } else {
                RCLCPP_ERROR(
                    node->get_logger(), "%s 长度 %zu 非法（只允许 1 或 %ld），退回内部默认值 %.1f", name, values.size(),
                    static_cast<long>(dof), fallback);
                return result;
            }
            if (clamp_to_urdf_velocity && fsm_factory->model_ != nullptr) {
                const Eigen::VectorXd& urdf_velocity = fsm_factory->model_->upper_joint_vel();
                if (urdf_velocity.size() == dof) {
                    for (Eigen::Index i = 0; i < dof; ++i) {
                        result(i) = std::min(result(i), urdf_velocity(i));
                    }
                }
            }
            return result;
        };

        const Eigen::VectorXd max_vel  = resolve("multi_traj_max_vel", 1.0, true);
        const Eigen::VectorXd max_acc  = resolve("multi_traj_max_acc", 2.0, false);
        const Eigen::VectorXd max_jerk = resolve("multi_traj_max_jerk", 10.0, false);

        std::string vel_text;
        std::string acc_text;
        std::string jerk_text;
        for (Eigen::Index i = 0; i < dof; ++i) {
            const std::string separator = i == 0 ? "" : ", ";
            vel_text += separator + std::to_string(max_vel(i));
            acc_text += separator + std::to_string(max_acc(i));
            jerk_text += separator + std::to_string(max_jerk(i));
        }
        RCLCPP_INFO(
            node->get_logger(), "multi waypoint limits: max_vel=[%s] rad/s, max_acc=[%s] rad/s^2, max_jerk=[%s] rad/s^3", vel_text.c_str(),
            acc_text.c_str(), jerk_text.c_str());
    }

    // 状态可观测性：~/state 话题 + current_state 参数，发布状态机「实际」所处的状态。
    // 用 wall timer 而非在 update() 里发布，避免在实时线程做 ROS 通信与参数写入。
    state_pub_   = node->create_publisher<std_msgs::msg::String>(robot_msgs::contracts::kControllerStateTopicLocal, rclcpp::QoS(1).transient_local());
    state_timer_ = node->create_wall_timer(std::chrono::milliseconds(500), [this]() { publish_current_state(); });

    // 命令可观测性：~/joint_command 发布上位机每周期下发的关节命令。
    // 命令只存在于 command interface，不在任何话题上；把最终写入接口的值拷成快照，
    // 再由 wall timer 以 100 Hz（实机 MCU 下行帧同频，约为 500 Hz 控制周期的 5 倍降采样）
    // 发布，rosbag 即可与 /joint_states 一起录下来做跟踪误差 / 延迟分析。
    // 快照缓冲在 on_configure 里按关节数分配。
    joint_command_pub_ = node->create_publisher<sensor_msgs::msg::JointState>("~/joint_command", rclcpp::QoS(10));
    joint_command_timer_ =
        node->create_wall_timer(std::chrono::milliseconds(10), [this]() { publish_joint_command(); });

    /**
     * @brief 参数在线更新校验回调
     *
     * 遍历本次请求更新的参数并逐项校验，只有全部通过才允许生效：
     * - @c exp_state：直接写入状态机工厂的期望状态名，不做范围校验；
     * - @c joints / @c command_interface_prefix：初始化后不可修改，一律拒绝；
     * - @c default_kp / @c default_kd / @c reset_joint_pos：长度不得超过关节数，
     *   以避免状态切换时重新分配内存；
     * - @c admittance_mass / @c admittance_damping / @c admittance_stiffness：
     *   维度不超过 6，质量必须为正、阻尼与刚度必须非负，且所有元素必须为有限值；
     * - 各时长/采样率参数：必须为正；@c reset_tolerance / @c reset_settle 必须非负；
     *   重复次数必须为正整数；
     * - 末端位置上下限：不允许为 NaN（允许 ±inf 表示不约束）。
     *
     * @param params 本次请求更新的参数列表。
     * @return rcl_interfaces::msg::SetParametersResult 校验结果；
     *         当存在非法值时 @c successful 置为 @c false 并通过 @c reason 说明原因。
     *
     * @note 本回调先校验整批参数、再写入运行态；只有整批通过才提交延迟写入，
     *       未知状态名的 idel 安全回退除外（该回退属于故障保护，必须立即生效）。
     * @warning 回调运行于参数服务线程，不应执行耗时或阻塞操作。
     * @see ArmController::on_init
     */
    param_cb_ = node->add_on_set_parameters_callback([this](const std::vector<rclcpp::Parameter>& params) {
        rcl_interfaces::msg::SetParametersResult result;
        result.successful = true;
        // 校验阶段只记录待写入值，整批通过后再一次性提交，避免被拒批次留下副作用。
        struct PendingWrites {
            bool exp_state = false;
            std::string exp_state_name;
            bool idel_fallback = false;
            bool torque_slew_rate = false;
            double torque_slew_rate_value = 0.0;
            bool payload = false;
            std::vector<double> payload_values;
            bool gravity_scale = false;
            double gravity_scale_value = 1.0;
            bool test_torque_joint = false;
            int test_torque_joint_value = 0;
            std::int64_t test_torque_armed_ns = 0;
            bool test_torque_value = false;
            double test_torque_value_value = 0.0;
            bool test_torque_duration = false;
            double test_torque_duration_value = 0.0;
        } pending;
        for (const auto& param : params) {
            auto name = param.get_name();
            if (name == robot_msgs::contracts::kExpStateParam) {
                // 期望状态名允许热更新，但先记录待写入值，由各状态的 check_switch() 在提交后消费。
                const std::string requested = param.as_string();
                if (real_mode_ && state_unavailable_on_real(requested)) {
                    // 物理上不成立的状态：拒绝而不是"进去但行为不对"。
                    result.successful = false;
                    result.reason     = requested
                                  + " is unavailable in real mode (MCU has no impedance gains / "
                                    "acceleration feedback, and joint6 has no motor)";
                    return result;
                }
                if (fsm_factory == nullptr || !fsm_factory->has_state(requested)) {
                    // 过期/未知状态名：调用方看到失败，FSM 内部安全回退 idel，避免 Fatal 停链。
                    result.successful = false;
                    result.reason     = requested + " is not a registered FSM state";
                    RCLCPP_WARN(get_node()->get_logger(),
                                "exp_state=%s is not registered; rejecting the update and falling back to idel",
                                requested.c_str());
                    // 安全回退必须立即生效，不受整批拒绝影响。
                    if (fsm_factory != nullptr) {
                        pending.idel_fallback = true;
                    }
                    return result;
                }
                pending.exp_state      = true;
                pending.exp_state_name = requested;
            } else if (name == "joints" || name == "command_interface_prefix" || name == "task_mapping"
                       || name == "end_effector_frame" || name == "base_comp_capable"
                       || name == "base_ff_capable" || name == "real_mode"
                       || name == "allow_constrained_traj"
                       || name == "idel_ff_gain" || name == "idel_ff_joint_mask" || name == "idel_ff_torque_limit"
                       || name == "idel_ff_transition_ramp_s" || name == "idel_ff_max_resonance_hz") {
                // 接口、任务空间映射、末端 frame、轨迹放行开关与 idel_ff 的前馈参数在构造阶段读取，
                // 热更新不会传播到已创建的状态/出口缓存，因此统一拒绝（A/B 用两次独立 launch）。
                result.successful = false;
                result.reason     = name + " cannot be changed after initialization";
                return result;
            } else if (name == "default_kp" || name == "default_kd" || name == "reset_joint_pos"
                       || name == "inertial_hold_kp" || name == "inertial_hold_kd") {
                // 数组长度不得超过关节数，避免运行时重新分配内存。
                if (param.as_double_array().size() > joints_name.size()) {
                    result.successful = false;
                    result.reason     = name + " size must be less than or equal to joints size";
                    return result;
                }
            } else if (name == "base_motion_topic") {
                // 空话题名会让订阅落到一个无意义的默认名上，属于配置错误。
                if (param.as_string().empty()) {
                    result.successful = false;
                    result.reason     = "base_motion_topic must not be empty";
                    return result;
                }
            } else if (name == "base_state_timeout" || name == "inertial_hold_max_extrapolation") {
                // 0 = 立即判超时 / 不外推；负值没有物理意义。
                const double value = param.as_double();
                if (!std::isfinite(value) || value < 0.0) {
                    result.successful = false;
                    result.reason     = name + " must be non-negative";
                    return result;
                }
            } else if (name == "inertial_hold_ik_iterations") {
                // 0 会让逆解一次都不迭代，直接退化成「永远失败」。
                if (param.as_int() <= 0) {
                    result.successful = false;
                    result.reason     = "inertial_hold_ik_iterations must be positive";
                    return result;
                }
            } else if (name == "inertial_hold_velocity_ff") {
                // 允许 0（关闭）与负值（验证符号），但不能是 NaN/Inf。
                if (!std::isfinite(param.as_double())) {
                    result.successful = false;
                    result.reason     = "inertial_hold_velocity_ff must be finite";
                    return result;
                }
            } else if (name == "admittance_mass" || name == "admittance_damping" || name == "admittance_stiffness") {
                // 导纳参数最多 6 维；质量必须为正，阻尼/刚度必须非负，且不能为 NaN/Inf。
                const auto values = param.as_double_array();
                if (values.size() > 6) {
                    result.successful = false;
                    result.reason     = name + " size must be less than or equal to 6";
                    return result;
                }
                for (const double value : values) {
                    if (!std::isfinite(value) || (name == "admittance_mass" && value <= 0.0)
                        || (name != "admittance_mass" && value < 0.0)) {
                        result.successful = false;
                        result.reason     = name + " contains an invalid value";
                        return result;
                    }
                }
            } else if (name == "gravity_compensation_scale") {
                // 只允许 [0, 1]：大于 1 会放大模型误差，负值会反向补偿。
                const double scale = param.as_double();
                if (!std::isfinite(scale) || scale < 0.0 || scale > 1.0) {
                    result.successful = false;
                    result.reason     = "gravity_compensation_scale must be within [0, 1]";
                    return result;
                }
                pending.gravity_scale       = true;
                pending.gravity_scale_value = scale;
            } else if (name == "payload") {
                PayloadParams parsed;
                std::string reason;
                if (!parse_payload_parameter(param.as_double_array(), &parsed, &reason)) {
                    result.successful = false;
                    result.reason     = reason;
                    return result;
                }
                pending.payload        = true;
                pending.payload_values = param.as_double_array();
            } else if (name == "torque_slew_rate") {
                // O19：力矩前馈斜率限制，允许 0（关闭）与正数；负值会反向斜坡。
                // 就地生效：单个 double，实时线程每周期读一次，不需要重启控制器。
                const double rate = param.as_double();
                if (!std::isfinite(rate) || rate < 0.0) {
                    result.successful = false;
                    result.reason     = "torque_slew_rate must be non-negative (0 disables the limiter)";
                    return result;
                }
                pending.torque_slew_rate       = true;
                pending.torque_slew_rate_value = rate;
            } else if (name == "test_torque_joint") {
                // O21：一次性力矩脉冲自检的目标关节。0 = 关闭；1..N = 第几个关节。
                // 写入即「上膛」：armed_ns 记下本次写入时刻，idel 的 run() 若在 30 s 内
                // 没取走就作废（见 IDELState::update_test_torque_pulse）。
                const int joint = param.as_int();
                if (joint < 0 || static_cast<std::size_t>(joint) > joints_name.size()) {
                    result.successful = false;
                    result.reason     = "test_torque_joint must be within [0, joints size]";
                    return result;
                }
                // 先记录关节号再记录时间戳，提交时保持同一顺序。
                pending.test_torque_joint       = true;
                pending.test_torque_joint_value = joint;
                pending.test_torque_armed_ns    = joint > 0 ? get_node()->now().nanoseconds() : 0;
            } else if (name == "test_torque_value") {
                // 与 arm_fsm.cpp 的 kMaxTestTorque 一致：直接给臂下力的通道不接受大值。
                const double value = param.as_double();
                if (!std::isfinite(value) || std::fabs(value) > 5.0) {
                    result.successful = false;
                    result.reason     = "test_torque_value must be finite and |value| <= 5 N·m";
                    return result;
                }
                pending.test_torque_value       = true;
                pending.test_torque_value_value = value;
            } else if (name == "test_torque_duration") {
                // 与 arm_fsm.cpp 的 kMaxTestPulseDuration 一致：不接受「忘了停」的长脉冲。
                const double duration = param.as_double();
                if (!std::isfinite(duration) || duration < 0.0 || duration > 0.5) {
                    result.successful = false;
                    result.reason     = "test_torque_duration must be within [0, 0.5] s";
                    return result;
                }
                pending.test_torque_duration       = true;
                pending.test_torque_duration_value = duration;
            } else if (name == "reset_duration") {
                // 复位持续时间必须为正。
                if (param.as_double() <= 0.0) {
                    result.successful = false;
                    result.reason     = "reset_duration must be positive";
                    return result;
                }
            } else if (name == "reset_tolerance") {
                // 复位到位容差允许为 0，但不能为负。
                if (param.as_double() < 0.0) {
                    result.successful = false;
                    result.reason     = "reset_tolerance must be non-negative";
                    return result;
                }
            } else if (name == "reset_settle") {
                // 复位宽限时长允许为 0（到位即退），但不能为负。
                if (param.as_double() < 0.0) {
                    result.successful = false;
                    result.reason     = "reset_settle must be non-negative";
                    return result;
                }
            } else if (name == "measure_trajectory_period") {
                // 辨识轨迹周期必须为正。
                if (param.as_double() <= 0.0) {
                    result.successful = false;
                    result.reason     = "measure_trajectory_period must be positive";
                    return result;
                }
            } else if (name == "measure_move_to_start_duration") {
                // 移动到辨识起点的时间必须为正。
                if (param.as_double() <= 0.0) {
                    result.successful = false;
                    result.reason     = "measure_move_to_start_duration must be positive";
                    return result;
                }
            } else if (name == "measure_trajectory_repeat_cnt") {
                // 辨识轨迹重复次数必须为正整数。
                if (param.as_int() <= 0) {
                    result.successful = false;
                    result.reason     = "measure_trajectory_repeat_cnt must be positive";
                    return result;
                }
            } else if (name == "measure_record_sample_rate") {
                // 记录采样率必须为正。
                if (param.as_double() <= 0.0) {
                    result.successful = false;
                    result.reason     = "measure_record_sample_rate must be positive";
                    return result;
                }
            } else if (name == "measure_trajectory_seed") {
                // 种子允许为 0（= 随机），但不能为负——libcmaes 收的是 uint64。
                if (param.as_int() < 0) {
                    result.successful = false;
                    result.reason     = "measure_trajectory_seed must be non-negative";
                    return result;
                }
            } else if (name == "measure_traj_torque_limit_rate") {
                // 0 = 关闭；打开时必须是 (0, 1] 的比例。
                const double rate = param.as_double();
                if (std::isnan(rate) || rate < 0.0 || rate > 1.0) {
                    result.successful = false;
                    result.reason     = "measure_traj_torque_limit_rate must be within [0, 1]";
                    return result;
                }
            } else if (name == "measure_end_effector_tool_offset") {
                // 工具偏移是长度，必须非负且有限（不允许 NaN/inf）。
                const double offset = param.as_double();
                if (!std::isfinite(offset) || offset < 0.0) {
                    result.successful = false;
                    result.reason     = "measure_end_effector_tool_offset must be finite and non-negative";
                    return result;
                }
            } else if (name == "measure_traj_collision_safe_distance" || name == "measure_traj_ground_clearance") {
                // 0 = 关闭；打开时是长度，必须非负且有限（不允许 NaN/inf）。
                const double length = param.as_double();
                if (!std::isfinite(length) || length < 0.0) {
                    result.successful = false;
                    result.reason     = name + " must be finite and non-negative (0 disables it)";
                    return result;
                }
            } else if (
                name == "measure_end_effector_x_lower_limit" || name == "measure_end_effector_x_upper_limit"
                || name == "measure_end_effector_y_lower_limit" || name == "measure_end_effector_y_upper_limit"
                || name == "measure_end_effector_z_lower_limit" || name == "measure_end_effector_z_upper_limit") {
                // 末端位置上下限允许 ±inf（表示不约束），但不允许 NaN。
                if (std::isnan(param.as_double())) {
                    result.successful = false;
                    result.reason     = name + " must not be NaN";
                    return result;
                }
            } else {
                // 其余参数不在此处校验。
            }
        }
        // 未知状态名的安全回退必须立即生效；其余写入只在整批校验通过时提交。
        if (pending.idel_fallback && fsm_factory != nullptr) {
            fsm_factory->exp_state_name = "idel";
        }
        if (result.successful) {
            if (pending.exp_state && fsm_factory != nullptr) {
                fsm_factory->exp_state_name = pending.exp_state_name;
            }
            if (pending.torque_slew_rate) {
                torque_slew_rate_ = pending.torque_slew_rate_value;
            }
            if (pending.gravity_scale && fsm_factory != nullptr) {
                fsm_factory->payload_state_->set_gravity_scale(pending.gravity_scale_value);
            }
            if (pending.payload && fsm_factory != nullptr) {
                PayloadParams parsed;
                std::string reason;
                if (parse_payload_parameter(pending.payload_values, &parsed, &reason)) {
                    double gravity_scale = 1.0;
                    if (pending.gravity_scale) {
                        gravity_scale = pending.gravity_scale_value;
                    } else {
                        get_node()->get_parameter("gravity_compensation_scale", gravity_scale);
                    }
                    fsm_factory->payload_state_->set(parsed, gravity_scale);
                }
            }
            if (fsm_factory != nullptr) {
                if (pending.test_torque_joint) {
                    fsm_factory->test_torque.armed_ns.store(pending.test_torque_armed_ns,
                                                            std::memory_order_relaxed);
                    fsm_factory->test_torque.joint.store(pending.test_torque_joint_value,
                                                         std::memory_order_relaxed);
                }
                if (pending.test_torque_value) {
                    fsm_factory->test_torque.value.store(pending.test_torque_value_value,
                                                         std::memory_order_relaxed);
                }
                if (pending.test_torque_duration) {
                    fsm_factory->test_torque.duration.store(pending.test_torque_duration_value,
                                                            std::memory_order_relaxed);
                }
            }
        }
        return result;
    });

    // 加载默认阻抗增益并按关节数对齐：先全部置 0，再仅覆盖参数中实际提供的分量，
    // 参数缺失或长度不足的关节保持 0 增益。
    std::vector<double> default_kp_param;
    std::vector<double> default_kd_param;
    node->get_parameter("default_kp", default_kp_param);
    node->get_parameter("default_kd", default_kd_param);
    default_kp.assign(joints_name.size(), 0.0f);
    default_kd.assign(joints_name.size(), 0.0f);
    for (std::size_t i = 0; i < std::min(default_kp.size(), default_kp_param.size()); ++i) {
        default_kp[i] = static_cast<float>(default_kp_param[i]);
    }
    for (std::size_t i = 0; i < std::min(default_kd.size(), default_kd_param.size()); ++i) {
        default_kd[i] = static_cast<float>(default_kd_param[i]);
    }

    // 读取初始期望状态并写入状态机工厂，作为状态机启动后的目标状态。
    std::string exp_state;
    node->get_parameter(robot_msgs::contracts::kExpStateParam, exp_state);
    if (real_mode_ && state_unavailable_on_real(exp_state)) {
        // YAML 里配错时不能静默降级成别的行为，直接拒绝并把期望状态拉回 idel。
        RCLCPP_ERROR(
            node->get_logger(), "实机模式不支持 exp_state=%s（MCU 无阻抗增益/加速度反馈，joint6 无电机），已改为 idel。",
            exp_state.c_str());
        exp_state = "idel";
    }
    if (!fsm_factory->has_state(exp_state)) {
        RCLCPP_WARN(node->get_logger(), "exp_state=%s is not a registered FSM state; using idel", exp_state.c_str());
        exp_state = "idel";
    }

    fsm_factory->exp_state_name = exp_state;
    return controller_interface::CallbackReturn::SUCCESS;
}

/**
 * @brief 发布状态机当前实际所处的状态
 *
 * 仅在状态名变化时发布一次，负载为零；状态未变化时不做任何 ROS 操作。
 * 话题消息为纯状态名（如 @c "idel" / @c "reset"），参数 @c current_state 同值。
 *
 * @note 运行于 wall timer 回调（非实时线程）。@c set_parameter() 是本地同步调用，
 *       不会等待参数服务往返，因此可以安全地在本回调中调用；
 *       但 @c update() 仍禁止任何 ROS 通信与参数写入。
 * @see ArmController::on_init
 */
void ArmController::publish_current_state() {
    if (!fsm_factory) {
        return;
    }
    const std::string& state = fsm_factory->current_state_name();
    if (state.empty() || state == published_state_name_) {
        return;
    }
    published_state_name_ = state;

    if (state_pub_) {
        std_msgs::msg::String message;
        message.data = state;
        state_pub_->publish(message);
    }
    // current_state 是纯输出参数，参数回调对它不做任何处理，这里写入不会影响 FSM。
    if (get_node()) {
        get_node()->set_parameter(rclcpp::Parameter("current_state", state));
    }
}

/**
 * @brief 把本周期最终写入命令接口的关节命令拷进快照（实时线程）
 *
 * 读的是 @c command_interfaces_（而不是状态机的 @c command_ 缓存），
 * 因此故障兜底 @ref ArmController::apply_safe_hold_and_idel() 写下的保持命令也会被录到，
 * 「录到的命令 == 真正下发给硬件/仿真的命令」这一条始终成立。
 *
 * @param time 本控制周期的时间戳；转成纳秒存进快照，供定时器填进 header.stamp。
 *
 * @note 用 @c std::try_to_lock：定时器正在读旧快照时直接跳过本周期，
 *       实时线程绝不等待（丢一帧快照不影响分析结论）。
 * @warning 运行于实时控制线程，只做定长拷贝，禁止分配与阻塞。
 */
void ArmController::cache_joint_command_snapshot(const rclcpp::Time& time) {
    const std::size_t joint_count = joints_name.size();
    if (joint_count == 0 || command_interfaces_.size() < joint_count * 6 ||
        joint_command_snapshot_.position.size() != joint_count) {
        return; // on_configure 尚未完成或接口数量不符
    }

    std::unique_lock<std::mutex> lock(joint_command_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return; // 定时器正在发布，跳过本周期
    }

    // 命令接口布局与 update() 里的写入顺序一致：position/velocity/effort/kp/kd/ki。
    for (std::size_t i = 0; i < joint_count; ++i) {
        joint_command_snapshot_.position[i] = command_interfaces_[i * kCommandInterfacesPerJoint + 0].get_value();
        joint_command_snapshot_.velocity[i] = command_interfaces_[i * kCommandInterfacesPerJoint + 1].get_value();
        joint_command_snapshot_.effort[i]   = command_interfaces_[i * kCommandInterfacesPerJoint + 2].get_value();
    }
    joint_command_snapshot_.stamp_ns = time.nanoseconds();
    joint_command_snapshot_.valid    = true;
}

/**
 * @brief 把快照发布成 @c ~/joint_command（@c sensor_msgs::msg::JointState）
 *
 * 消息字段语义（与 @c /joint_states 同名同义，方便直接对比）：
 * - @c name    ：关节名，与 @c /joint_states 完全一致；
 * - @c position：下发的关节位置命令（rad）；
 * - @c velocity：下发的关节速度命令（rad/s）；
 * - @c effort  ：下发的力矩前馈（N·m）。
 *
 * @note 快照里的 @c stamp_ns 来自控制周期，因此本话题与 @c /joint_states 同一时钟；
 *       两者按 header.stamp 直接对齐，不需要 bag 的接收时间戳。
 * @note kp/kd/ki 不在 JointState 里，命令增益以 YAML 为准（实机固件也不接收增益）。
 */
void ArmController::publish_joint_command() {
    std::lock_guard<std::mutex> lock(joint_command_mutex_);
    const std::size_t joint_count = joint_command_snapshot_.position.size();
    if (!joint_command_snapshot_.valid || joint_count == 0 || joint_command_msg_.position.size() != joint_count) {
        return; // 尚未开始控制（未 configure）或缓冲未就绪
    }

    // 纳秒拆成 sec/nanosec：time.nanoseconds() 是同一时钟下的累计值。
    joint_command_msg_.header.stamp.sec     = static_cast<int32_t>(joint_command_snapshot_.stamp_ns / 1000000000LL);
    joint_command_msg_.header.stamp.nanosec = static_cast<uint32_t>(joint_command_snapshot_.stamp_ns % 1000000000LL);
    std::copy(
        joint_command_snapshot_.position.begin(), joint_command_snapshot_.position.end(),
        joint_command_msg_.position.begin());
    std::copy(
        joint_command_snapshot_.velocity.begin(), joint_command_snapshot_.velocity.end(),
        joint_command_msg_.velocity.begin());
    std::copy(
        joint_command_snapshot_.effort.begin(), joint_command_snapshot_.effort.end(), joint_command_msg_.effort.begin());
    joint_command_pub_->publish(joint_command_msg_);
}




/**
 * @brief 生命周期配置回调
 *
 * 依据已确定的关节数量预分配状态机工厂的状态缓存与命令缓存，
 * 确保后续实时更新路径 @ref ArmController::update() 中不再发生动态内存分配。
 *
 * @param previous_state 控制器进入本状态前的生命周期状态；本实现未使用。
 * @return 配置结果，始终返回 @c SUCCESS。
 *
 * @throws std::length_error 当请求的关节数超过容器上限时（正常场景不会发生）。
 * @throws std::bad_alloc    当预分配内存失败时。
 * @note 这是最后一个允许分配内存的阶段之一，@c resize 之后缓冲容量固定不再增长。
 * @warning 必须在 @ref ArmController::on_init() 成功执行之后调用，
 *          否则 @c joints_name 为空且 @c fsm_factory 尚未创建。
 * @see ArmController::on_activate
 * @see ArmController::update
 */
controller_interface::CallbackReturn ArmController::on_configure(const rclcpp_lifecycle::State& previous_state) {
    (void)previous_state;
    // 按关节数为状态与命令缓存一次性预分配，保证实时路径零分配。
    fsm_factory->state_.resize(joints_name.size());
    fsm_factory->command_.resize(joints_name.size());
    fsm_factory->payload_torque_buffer_.setZero(static_cast<Eigen::Index>(joints_name.size()));
    // 关节加速度缓存（docs/bugs.md O8）：从 state interface 读，供 measure 记录。
    fsm_factory->state_acceleration_.assign(joints_name.size(), 0.0);

    // 关节命令快照（~/joint_command）同样在这里定容：update() 只做逐元素赋值，
    // 定时器发布时直接复用预分配消息，两处都不再申请内存。
    joint_command_snapshot_.position.assign(joints_name.size(), 0.0);
    joint_command_snapshot_.velocity.assign(joints_name.size(), 0.0);
    joint_command_snapshot_.effort.assign(joints_name.size(), 0.0);
    joint_command_snapshot_.stamp_ns = 0;
    joint_command_snapshot_.valid    = false;
    joint_command_msg_.name          = joints_name;
    joint_command_msg_.position.assign(joints_name.size(), 0.0);
    joint_command_msg_.velocity.assign(joints_name.size(), 0.0);
    joint_command_msg_.effort.assign(joints_name.size(), 0.0);

    // 力矩斜率限制的「上周期值」同样在这里定容（O19），update() 只做逐元素读写。
    last_effort_.assign(joints_name.size(), 0.0);

    // idel 基座前馈的独立通道与出口限幅：同样在非实时阶段定容。
    fsm_factory->base_ff_torque_.assign(joints_name.size(), 0.0f);
    base_ff_ramped_.assign(joints_name.size(), 0.0);
    base_ff_motion_ramped_.assign(joints_name.size(), 0.0);
    base_ff_motion_torque_.assign(joints_name.size(), 0.0);
    motion_ff_state_.setZero(static_cast<Eigen::Index>(joints_name.size()));
    motion_ff_torque_.setZero(static_cast<Eigen::Index>(joints_name.size()));
    effort_limit_.assign(joints_name.size(), 50.0);
    const Eigen::VectorXd urdf_effort =
        fsm_factory->model_ != nullptr ? fsm_factory->model_->upper_joint_effort() : Eigen::VectorXd();
    for (std::size_t i = 0; i < joints_name.size(); ++i) {
        const double limit =
            (i < static_cast<std::size_t>(urdf_effort.size()) && urdf_effort(static_cast<Eigen::Index>(i)) > 0.0)
                ? urdf_effort(static_cast<Eigen::Index>(i))
                : 50.0;
        effort_limit_[i] = limit * base_ff_torque_limit_;
    }
    for (auto& count : fsm_factory->base_ff_saturation_count_) {
        count.store(0, std::memory_order_relaxed);
    }
    return controller_interface::ControllerInterface::CallbackReturn::SUCCESS;
}

/**
 * @brief 生命周期激活回调
 *
 * 在控制器开始周期执行前，用当前硬件的关节位置初始化状态机命令缓存，
 * 使首个控制周期的期望位置等于当前实际位置，避免上电瞬间产生位置跳变；
 * 同时把速度、力矩与积分项清零，并使用缓存的默认 kp/kd。
 *
 * @param previous_state 控制器进入本状态前的生命周期状态；本实现未使用。
 * @return 激活结果，始终返回 @c SUCCESS。
 *
 * @note 仅当状态接口数量等于 @c joints_name.size()*3 且命令缓存长度与关节数一致时
 *       才执行初始化；条件不满足时静默跳过，由后续接口检查兜底。
 * @warning 若接口数量与关节数不匹配，命令缓存不会被初始化，可能沿用上一次的期望值。
 * @see ArmController::on_configure
 * @see ArmController::update
 */
controller_interface::CallbackReturn ArmController::on_activate(const rclcpp_lifecycle::State& previous_state) {
    (void)previous_state;
    // 每个关节的状态接口：position/velocity/effort，可选 acceleration。
    // 步长用「接口总数 / 关节数」推算，而不是写死 3——URDF 里加了 acceleration
    // 之后同一套代码仍然成立（见 docs/bugs.md O8）。
    const std::size_t state_stride = joints_name.empty() ? 0 : state_interfaces_.size() / joints_name.size();
    if (state_stride >= 3 && fsm_factory->command_.size() == joints_name.size()) {
        for (std::size_t i = 0; i < joints_name.size(); ++i) {
            fsm_factory->command_[i].position = static_cast<float>(state_interfaces_[i * state_stride + 0].get_value());
            fsm_factory->command_[i].velocity = 0.0f; // 上电初始速度指令清零
            fsm_factory->command_[i].torque   = 0.0f; // 上电初始力矩/前馈清零
            fsm_factory->command_[i].kp       = default_kp[i];
            fsm_factory->command_[i].kd       = default_kd[i];
            fsm_factory->command_[i].ki       = 0.0f; // 不启用积分项
        }
    }

    // 斜率限制的起点与上电力矩一致（0），首周期从 0 平滑爬升，不会一上电就打满前馈。
    std::fill(last_effort_.begin(), last_effort_.end(), 0.0);
    // 基座前馈通道同样从 0 开始，避免控制器重新激活时把上一轮的前馈带回来。
    std::fill(base_ff_ramped_.begin(), base_ff_ramped_.end(), 0.0);
    std::fill(base_ff_motion_ramped_.begin(), base_ff_motion_ramped_.end(), 0.0);
    std::fill(base_ff_motion_torque_.begin(), base_ff_motion_torque_.end(), 0.0);
    if (fsm_factory) {
        std::fill(fsm_factory->base_ff_torque_.begin(), fsm_factory->base_ff_torque_.end(), 0.0f);
        fsm_factory->base_ff_active_.store(false, std::memory_order_relaxed);
        fsm_factory->base_ff_channel_.store(
            static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
        for (auto& count : fsm_factory->base_ff_saturation_count_) {
            count.store(0, std::memory_order_relaxed);
        }
    }
    return controller_interface::ControllerInterface::CallbackReturn::SUCCESS;
}

/**
 * @brief 生命周期停用回调
 *
 * 控制器被停用时调用。本实现不释放资源（缓存留待下次 configure 复用），
 * 也不强制输出保持命令，交由 controller_manager 完成。
 *
 * @param previous_state 控制器进入本状态前的生命周期状态；本实现未使用。
 * @return 始终返回 @c SUCCESS。
 * @note 停用后 @ref ArmController::update() 将不再被周期调用。
 */
controller_interface::CallbackReturn ArmController::on_deactivate(const rclcpp_lifecycle::State& previous_state) {
    (void)previous_state;
    return controller_interface::ControllerInterface::CallbackReturn::SUCCESS;
}

/**
 * @brief 对单个关节的力矩前馈做斜率限制（O19）
 *
 * 用法见 @ref update()：状态机算出的 effort 目标先过这里，再写进命令接口。
 * @c dt <= 0（或斜率限制被关闭、或下标越界）时不做限速，但仍把目标记录下来。
 *
 * @param index  关节下标
 * @param target 力矩目标（N·m）
 * @param dt     控制周期（秒）
 * @return 实际写出的力矩值
 */
double ArmController::limit_effort_slew(std::size_t index, double target, double dt) {
    if (index >= last_effort_.size()) {
        return target;
    }

    double& last = last_effort_[index];
    if (!(torque_slew_rate_ > 0.0) || !(dt > 0.0) || !std::isfinite(target)) {
        // 关闭 / 周期不可用 / 目标非有限值：直接跟随。非有限值不记录，避免污染下一次限速。
        if (std::isfinite(target)) {
            last = target;
        }
        return target;
    }

    const double max_step = torque_slew_rate_ * dt;
    if (target > last + max_step) {
        last += max_step;
    } else if (target < last - max_step) {
        last -= max_step;
    } else {
        last = target;
    }
    return last;
}

/**
 * @brief 故障兜底：锁定当前实测位置并请求切回 idel
 *
 * 控制器内唯一的故障裁决点。状态机报告可恢复故障或结构损坏时调用，
 * 使机械臂原地保持而不是失去力矩坠落，并把期望状态切回 @c idel。
 *
 * @param reason 故障原因（仅用于限流日志）
 * @param dt     控制周期（秒），用于力矩斜率限制（O19）
 *
 * @note 下一周期由状态机自身完成 @c exit/@c enter 切换到 @c idel；本函数不直接
 *       修改 @c current_state_name_，避免绕过状态机的进入/退出语义。
 * @warning 运行于实时控制线程，仅做标量运算与接口写入，禁止分配与阻塞。
 * @see ArmController::update
 */
void ArmController::apply_safe_hold_and_idel(const char* reason, double dt) {
    // 位置锁定为当前实测值，速度/力矩/积分项清零，仅保留默认 kp/kd，避免失控运动。
    //
    // 同时写入状态机的命令缓存 command_：切回 idel 的那一周期，FSMFactory::run()
    // 只做 exit/enter 而不调用状态的 run()，update() 会直接下发 command_；若这里不更新，
    // 就会把故障前最后一次算出的陈旧指令写回硬件。
    const std::size_t state_stride = joints_name.empty() ? 0 : state_interfaces_.size() / joints_name.size();
    for (std::size_t i = 0; i < joints_name.size(); i++) {
        const double hold_position = state_interfaces_[i * state_stride + 0].get_value();
        const double hold_kp       = static_cast<double>(default_kp[i]);
        const double hold_kd       = static_cast<double>(default_kd[i]);

        if (fsm_factory) {
            auto& command    = fsm_factory->command_[i];
            command.position = static_cast<float>(hold_position);
            command.velocity = 0.0f;
            command.torque   = 0.0f;
            command.kp       = static_cast<float>(hold_kp);
            command.kd       = static_cast<float>(hold_kd);
            command.ki       = 0.0f;
        }

        // 故障交接同样要力矩连续（O19）：这里的目标是 0，按斜率限制爬过去，
        // 否则故障前最后一次的数十 N·m 会在一帧内消失。
        const double hold_torque = limit_effort_slew(i, 0.0, dt);

        command_interfaces_[i * kCommandInterfacesPerJoint + 0].set_value(hold_position);
        command_interfaces_[i * kCommandInterfacesPerJoint + 1].set_value(0.0);
        command_interfaces_[i * kCommandInterfacesPerJoint + 2].set_value(hold_torque);
        command_interfaces_[i * kCommandInterfacesPerJoint + 3].set_value(hold_kp);
        command_interfaces_[i * kCommandInterfacesPerJoint + 4].set_value(hold_kd);
        command_interfaces_[i * kCommandInterfacesPerJoint + 5].set_value(0.0);
    }

    if (fsm_factory) {
        fsm_factory->exp_state_name = "idel";
        // 安全回退进入 idel 时，前馈需走低加速度重启用门禁。
        fsm_factory->pending_safe_idel_entry.store(true, std::memory_order_relaxed);
    }

    // 状态在 run() 返回 false 前会记录失败阶段（FSM::fault_stage），这里一并打出。
    // 否则把故障策略收拢到一处之后，会丢失「到底是采样、逆解还是逆动力学失败」这一
    // 关键定位信息——这正是原先 17 处兜底各自携带 stage 参数的作用。
    const char* stage = nullptr;
    if (fsm_factory) {
        const FSM* fsm = fsm_factory->current_fsm();
        if (fsm != nullptr) {
            stage = fsm->fault_stage();
        }
    }

    RCLCPP_ERROR_THROTTLE(
        get_node()->get_logger(), *get_node()->get_clock(), arm_log::kThrottleSlow,
        "safety hold (%s) in state '%s'%s%s; holding the current joint position and switching to idel", reason,
        fsm_factory ? fsm_factory->current_state_name().c_str() : "<unknown>", stage != nullptr ? " at stage: " : "",
        stage != nullptr ? stage : "");
}

int ArmController::first_joint_limit_violation() const {
    if (!fsm_factory || !fsm_factory->model_) {
        return -1;
    }

    const Eigen::VectorXd& lower = fsm_factory->model_->lower_joint_limit();
    const Eigen::VectorXd& upper = fsm_factory->model_->upper_joint_limit();
    if (lower.size() != static_cast<Eigen::Index>(joints_name.size()) || upper.size() != static_cast<Eigen::Index>(joints_name.size())
        || !lower.allFinite() || !upper.allFinite()) {
        // 模型没有提供可用的限位信息时不做判断，交由状态机自身的检查负责。
        return -1;
    }

    for (std::size_t i = 0; i < joints_name.size(); i++) {
        const auto index      = static_cast<Eigen::Index>(i);
        const double position = fsm_factory->state_[i].position;
        if (position < lower(index) - kJointLimitFaultSlack || position > upper(index) + kJointLimitFaultSlack) {
            return static_cast<int>(i);
        }
    }
    return -1;
}

/**
 * @brief 实时周期更新回调（核心控制环）
 *
 * 由 controller_manager 以固定周期（项目默认 500 Hz）调用，须保持实时安全：
 * 仅进行接口读写、标量运算与状态机调度，禁止读取 ROS 参数、禁止动态内存分配。
 * 处理流程：
 * -# 从 @c state_interfaces_ 读取每个关节的位置/速度/力矩，写入状态机工厂的状态缓存；
 * -# 调用 @ref FSMArmControlFactory::run() 推进状态机并取得 @ref RunResult；
 * -# 可恢复故障（求解失败、状态拒绝进入/离开等）：锁定当前位置、请求切回 @c idel，
 *    并返回 @c OK —— **不停用控制器链**，否则力矩消失会导致机械臂坠落；
 * -# 结构损坏（状态名不存在等代码缺陷）：同样先保持一拍，再返回 @c ERROR；
 * -# 否则将状态机计算出的位置/速度/力矩/kp/kd/ki 逐项写入命令接口，返回 @c OK。
 *
 * @param time   当前 ROS 时间戳，传给状态机用于轨迹/计时等时间相关逻辑。
 * @param period 距上一次更新的周期时长；用于力矩前馈的斜率限制（O19）。
 * @return 控制器执行结果：
 * @retval OK    本周期正常，命令已成功下发；可恢复故障也返回 @c OK；
 * @retval ERROR 仅当状态机结构损坏时返回，此时已下发保持命令。
 *
 * @note 状态接口布局为每关节 3 个（position/velocity/effort），
 *       命令接口布局为每关节 6 个（position/velocity/effort/kp/kd/ki）。
 * @warning 本函数运行于实时控制线程，除限流日志外不得进行阻塞或分配内存的操作。
 * @see ArmController::on_activate
 * @see ArmController::apply_safe_hold_and_idel
 * @see FSMArmControlFactory::run
 */
void ArmController::update_motion_base_feedforward(const rclcpp::Time& time) {
    if (fsm_factory == nullptr || fsm_factory->model_ == nullptr) {
        return;
    }

    // 清零当前运动通道，但不碰 idel 的 kIdle（两者共用一个力矩 buffer）。
    const auto clear_motion = [this]() {
        std::fill(base_ff_motion_torque_.begin(), base_ff_motion_torque_.end(), 0.0);
        if (fsm_factory->base_ff_channel_.load(std::memory_order_relaxed)
            == static_cast<int>(FSMArmControlFactory::BaseFfChannel::kMotion)) {
            for (auto& value : fsm_factory->base_ff_torque_) {
                value = 0.0f;
            }
            fsm_factory->base_ff_active_.store(false, std::memory_order_relaxed);
            fsm_factory->base_ff_channel_.store(
                static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
        }
    };

    // 严格授权： channel 与当前状态不匹配时清整个快通道，防止旧通道残留输出。
    const auto channel_now = static_cast<FSMArmControlFactory::BaseFfChannel>(
        fsm_factory->base_ff_channel_.load(std::memory_order_relaxed));
    const auto current_state = fsm_factory->current_state_name();
    const bool channel_ok =
        (channel_now == FSMArmControlFactory::BaseFfChannel::kNone)
        || (channel_now == FSMArmControlFactory::BaseFfChannel::kIdle && current_state == "idel")
        || (channel_now == FSMArmControlFactory::BaseFfChannel::kMotion
            && state_accepts_motion_ff(current_state));
    if (!channel_ok) {
        RCLCPP_WARN_THROTTLE(
            get_node()->get_logger(), *get_node()->get_clock(), arm_log::kThrottleSlow,
            "base FF channel %d is not allowed in state '%s'; clearing feedforward channel",
            static_cast<int>(channel_now), current_state.c_str());
        std::fill(base_ff_motion_torque_.begin(), base_ff_motion_torque_.end(), 0.0);
        for (auto& value : fsm_factory->base_ff_torque_) {
            value = 0.0f;
        }
        fsm_factory->base_ff_active_.store(false, std::memory_order_relaxed);
        fsm_factory->base_ff_channel_.store(
            static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    }

    if (!base_ff_motion_enable_ || !state_accepts_motion_ff(fsm_factory->current_state_name())
        || fsm_factory->base_motion_ == nullptr || fsm_factory->state_.size() != joints_name.size()) {
        clear_motion();
        return;
    }

    arm_controller::BaseMotionSample fresh;
    if (fsm_factory->base_motion_->copy_latest(&fresh)) {
        if (fresh.stamp_ns > last_base_.stamp_ns) {
            last_base_ = fresh;
        }
    } else if (!fsm_factory->base_motion_->ready()) {
        clear_motion();
        return;
    }

    const int64_t now_ns = time.nanoseconds();
    if (last_base_.stamp_ns <= 0) {
        clear_motion();
        return;
    }
    const int64_t age_ns = now_ns - last_base_.stamp_ns;
    if (age_ns > base_state_timeout_ns_ || age_ns < -base_state_timeout_ns_) {
        clear_motion();
        return;
    }

    // world 系加速度/角速度/角加速度 → base 系（Pinocchio 模型的「world」就是基座系）。
    const arm_controller::BaseMotionSample sample =
        arm_controller::extrapolate_base_motion(last_base_, now_ns, base_comp_extrapolation_ns_);
    const Eigen::Matrix3d world_to_base        = sample.orientation.toRotationMatrix().transpose();
    const Eigen::Vector3d linear_acceleration  = world_to_base * sample.linear_acceleration;
    const Eigen::Vector3d angular_velocity     = world_to_base * sample.angular_velocity;
    const Eigen::Vector3d angular_acceleration = world_to_base * sample.angular_acceleration;
    if (!linear_acceleration.allFinite() || !angular_velocity.allFinite() || !angular_acceleration.allFinite()) {
        clear_motion();
        return;
    }

    const Eigen::Index dof = static_cast<Eigen::Index>(joints_name.size());
    if (motion_ff_state_.size() != dof) {
        motion_ff_state_.setZero(dof);
    }
    if (motion_ff_torque_.size() != dof) {
        motion_ff_torque_.setZero(dof);
    }
    for (Eigen::Index i = 0; i < dof; ++i) {
        motion_ff_state_(i) = fsm_factory->state_[static_cast<std::size_t>(i)].position;
    }

    if (!fsm_factory->model_->base_motion_torque(
            motion_ff_state_, linear_acceleration, angular_velocity, angular_acceleration, &motion_ff_torque_)) {
        clear_motion();
        return;
    }

    for (std::size_t i = 0; i < joints_name.size(); ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        double value     = motion_ff_torque_(index) * base_ff_motion_gain_;
        if (i < base_ff_motion_mask_.size() && base_ff_motion_mask_[i] == 0) {
            value = 0.0;
        }
        if (!std::isfinite(value)) {
            value = 0.0;
        }
        base_ff_motion_torque_[i] = value;
        if (i < fsm_factory->base_ff_torque_.size()) {
            fsm_factory->base_ff_torque_[i] = static_cast<float>(value);
        }
    }
    fsm_factory->base_ff_channel_.store(
        static_cast<int>(FSMArmControlFactory::BaseFfChannel::kMotion), std::memory_order_relaxed);
}

controller_interface::return_type ArmController::update(const rclcpp::Time& time, const rclcpp::Duration& period) {
    // 力矩斜率限制用的周期（O19）。取不到有效周期时按「不限速」处理，只记录不削峰：
    // 限速本身是平滑手段，不能因为周期无效就把力矩冻在原地。
    const double dt = period.seconds();

    // 读取硬件反馈，刷新状态机工厂的关节状态缓存（每关节 position/velocity/effort，
    // 若 URDF 声明了 acceleration 再多一个——见 docs/bugs.md O8）。
    const std::size_t state_stride = joints_name.empty() ? 0 : state_interfaces_.size() / joints_name.size();
    for (std::size_t i = 0; i < joints_name.size(); i++) {
        fsm_factory->state_[i].position = static_cast<float>(state_interfaces_[i * state_stride + 0].get_value());
        fsm_factory->state_[i].velocity = static_cast<float>(state_interfaces_[i * state_stride + 1].get_value());
        fsm_factory->state_[i].torque   = static_cast<float>(state_interfaces_[i * state_stride + 2].get_value());
        if (state_stride >= 4 && i < fsm_factory->state_acceleration_.size()) {
            fsm_factory->state_acceleration_[i] = state_interfaces_[i * state_stride + 3].get_value();
        }
    }

    // 关节越限检查：**只做诊断上报，不改变状态、不覆盖指令**。
    //
    // 为什么不在这里强制切回 idel：越限时既想禁止运动、又必须允许运动才能把机械臂
    // 带回限位以内，强制切回会把外部后续下发的合法指令一并覆盖掉，形成死锁。
    // 安全处置交给状态机自身的失败处理——IK 类状态在非法位形上会求解失败，走
    // RunResult::Recoverable 分支保持并切回 idel；关节空间运动则不受影响，正好
    // 是恢复路径。本检查的价值在于让越限被**显式看见**，而不是以「逆解莫名失败」
    // 的形式表现出来。
    const int violated_joint = first_joint_limit_violation();
    if (violated_joint >= 0) {
        RCLCPP_ERROR_THROTTLE(
            get_node()->get_logger(), *get_node()->get_clock(), arm_log::kThrottleSlow,
            "joint%zu is outside its model limit (%.4f rad); check the model limits and the commanded motion",
            static_cast<std::size_t>(violated_joint) + 1,
            static_cast<double>(fsm_factory->state_[static_cast<std::size_t>(violated_joint)].position));
    }

    // 推进状态机：内部完成状态切换、轨迹求解与控制量计算。
    const RunResult result = fsm_factory->run(time);

    if (result == RunResult::Fatal) {
        // 状态机结构损坏（状态名不存在、指针为空）：属于代码缺陷。
        // 停用链条前也先保持一拍，尽量避免机械臂在停用瞬间失去力矩。
        // 故障保持**不豁免**限速：把力矩平滑地拉到 0 比一帧内消失更安全。
        apply_safe_hold_and_idel("state machine structure fault", dt);
        cache_joint_command_snapshot(time);
        return controller_interface::return_type::ERROR;
    }

    if (result == RunResult::Recoverable) {
        // 可恢复故障：锁定当前位置并切回 idel，但**不停用控制器链**。
        // 返回 ERROR 会让 controller_manager 停用整条链，力矩消失导致坠落。
        apply_safe_hold_and_idel("state machine reported a failure", dt);
        cache_joint_command_snapshot(time);
        return controller_interface::return_type::OK;
    }

    // 运动态基座加速度前馈：在状态机推进之后、写接口之前统一计算。放在这里而不是
    // 各状态内部，是为了让 joint_traj / cart_traj / servo / admittance 共用一份实现，
    // 且与 idel 的 kIdle 通道互不干扰。
    update_motion_base_feedforward(time);

    // measure / teach_pendant 自己产生前馈（激励轨迹、示教重力项），限速会改写它们
    // 真正下发的力矩，因此按「本周期结束时的状态」判断是否豁免；离开这两个状态的
    // 第一周期就不再豁免，于是能平滑地把力矩带回保持值。
    const double slew_dt = state_owns_torque_feedforward(fsm_factory->current_state_name()) ? 0.0 : dt;

    // 基座前馈的力矩出口拆成两路：
    //   慢通道 = 重力/轨迹前馈（command_.torque），继续走 torque_slew_rate；
    //   快通道 = 基座加速度前馈（base_ff_torque_），单独一阶斜坡、绕过限速器，
    //            否则 300 N·m/s 在 500 Hz 下每拍只允许 0.6 N·m，几 N·m 的 8 Hz 前馈
    //            会被削成三角波并产生明显相移。
    // 快通道按来源分两条互斥的斜坡：hold（进出平滑，默认 0.1 s）与 motion（直通，默认 0）。
    // 之所以拆开：hold 的斜坡是一阶低通，tau≈33 ms 对应 4.8 Hz，在 4 Hz 闭环模态处已有
    // 约 −40° 相移；运动态要覆盖 2–12 Hz 抖动就不能再套同一个滤波器。
    // 两路相加后做逐关节幅值 clamp（默认 1.0 × URDF effort = 50 N·m），并累计饱和拍数。
    // 注意：位置环的 kp/kd 项在链式 SimPidController 内部计算，不在本出口；本 clamp
    // 覆盖的是「重力+轨迹前馈+基座前馈」这部分，力矩主体在这里。
    const auto channel = static_cast<FSMArmControlFactory::BaseFfChannel>(
        fsm_factory->base_ff_channel_.load(std::memory_order_relaxed));
    const double hold_ramp_tau   = base_ff_transition_ramp_s_ / 3.0;
    const double hold_ramp_alpha = (hold_ramp_tau > 0.0 && dt > 0.0) ? (1.0 - std::exp(-dt / hold_ramp_tau)) : 1.0;
    const double motion_ramp_tau   = base_ff_motion_ramp_s_ / 3.0;
    const double motion_ramp_alpha = (motion_ramp_tau > 0.0 && dt > 0.0) ? (1.0 - std::exp(-dt / motion_ramp_tau)) : 1.0;

    // 状态机运行正常：下发每关节 6 个命令，顺序为 position/velocity/effort/kp/kd/ki。
    for (std::size_t i = 0; i < joints_name.size(); i++) {
        command_interfaces_[i * kCommandInterfacesPerJoint + 0].set_value(static_cast<double>(fsm_factory->command_[i].position));
        command_interfaces_[i * kCommandInterfacesPerJoint + 1].set_value(static_cast<double>(fsm_factory->command_[i].velocity));

        const double slow =
            limit_effort_slew(i, static_cast<double>(fsm_factory->command_[i].torque), slew_dt);
        const double channel_target =
            (i < fsm_factory->base_ff_torque_.size()) ? static_cast<double>(fsm_factory->base_ff_torque_[i]) : 0.0;
        const double hold_target =
            channel == FSMArmControlFactory::BaseFfChannel::kIdle ? channel_target : 0.0;
        const double motion_target =
            channel == FSMArmControlFactory::BaseFfChannel::kMotion ? channel_target : 0.0;
        base_ff_ramped_[i] += hold_ramp_alpha * (hold_target - base_ff_ramped_[i]);
        base_ff_motion_ramped_[i] += motion_ramp_alpha * (motion_target - base_ff_motion_ramped_[i]);

        double total = slow + base_ff_ramped_[i] + base_ff_motion_ramped_[i];
        const double limit = effort_limit_[i];
        if (total > limit) {
            total = limit;
            if (i < fsm_factory->base_ff_saturation_count_.size()) {
                fsm_factory->base_ff_saturation_count_[i].fetch_add(1, std::memory_order_relaxed);
            }
        } else if (total < -limit) {
            total = -limit;
            if (i < fsm_factory->base_ff_saturation_count_.size()) {
                fsm_factory->base_ff_saturation_count_[i].fetch_add(1, std::memory_order_relaxed);
            }
        }
        command_interfaces_[i * kCommandInterfacesPerJoint + 2].set_value(total);

        command_interfaces_[i * kCommandInterfacesPerJoint + 3].set_value(static_cast<double>(fsm_factory->command_[i].kp));
        command_interfaces_[i * kCommandInterfacesPerJoint + 4].set_value(static_cast<double>(fsm_factory->command_[i].kd));
        command_interfaces_[i * kCommandInterfacesPerJoint + 5].set_value(static_cast<double>(fsm_factory->command_[i].ki));
    }

    // 录下真正写进接口的命令（含故障保持路径），供 rosbag 与 /joint_states 一起录制。
    cache_joint_command_snapshot(time);

    return controller_interface::return_type::OK;
}

/**
 * @brief 声明控制器所需的命令接口
 *
 * 为每个关节声明 6 个 @c INDIVIDUAL 类型的命令接口，命名格式为
 * @c <prefix>/<joint>/<interface>，其中 @c prefix 取自 @c command_interface_prefix
 * （为空时省略）；接口名依次为 @c position、@c velocity、@c effort、@c kp、@c kd、@c ki。
 *
 * @return 命令接口配置，类型为 @c interface_configuration_type::INDIVIDUAL。
 *
 * @note 该声明在控制器加载时用于接口匹配，依赖 @ref ArmController::on_init() 中读取到的
 *       @c joints_name 与 @c command_interface_prefix_。
 * @warning 若 @c command_interface_prefix_ 在运行时被修改，将导致与实际硬件接口不匹配。
 * @see ArmController::state_interface_configuration
 * @see ArmController::update
 */
controller_interface::InterfaceConfiguration ArmController::command_interface_configuration() const {
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto& name : joints_name) {
        // 前缀为空时直接使用关节名，否则拼接为 <prefix>/<joint>。
        const auto command_name = command_interface_prefix_.empty() ? name : command_interface_prefix_ + "/" + name;
        cfg.names.push_back(command_name + "/position");
        cfg.names.push_back(command_name + "/velocity");
        cfg.names.push_back(command_name + "/effort");
        cfg.names.push_back(command_name + "/kp");
        cfg.names.push_back(command_name + "/kd");
        cfg.names.push_back(command_name + "/ki");
    }
    return cfg;
}

/**
 * @brief 声明控制器所需的硬件状态接口
 *
 * 为每个关节声明 3 个 @c INDIVIDUAL 类型的状态接口，命名格式为
 * @c <joint>/<interface>，接口名依次为 @c position、@c velocity、@c effort。
 *
 * @return 状态接口配置，类型为 @c interface_configuration_type::INDIVIDUAL。
 *
 * @note 状态接口不使用 @c command_interface_prefix_ 前缀，直接以关节名命名。
 * @see ArmController::command_interface_configuration
 * @see ArmController::on_activate
 * @see ArmController::update
 */
controller_interface::InterfaceConfiguration ArmController::state_interface_configuration() const {
    controller_interface::InterfaceConfiguration cfg;
    cfg.type = controller_interface::interface_configuration_type::INDIVIDUAL;

    for (const auto& name : joints_name) {
        cfg.names.push_back(name + "/position");
        cfg.names.push_back(name + "/velocity");
        cfg.names.push_back(name + "/effort");
        // 关节加速度：mujoco_ros2_control 从 qacc 导出；实机接口若不上报则恒为 0，
        // measure 会据此在 CSV 里写 acc_* 列（docs/bugs.md O8）。
        cfg.names.push_back(name + "/acceleration");
    }
    return cfg;
}

} // namespace arm_controller

/**
 * @brief 通过 pluginlib 导出控制器插件
 *
 * 将 @ref arm_controller::ArmController 注册为
 * @c controller_interface::ControllerInterface 的实现，
 * 使 controller_manager 能够以插件名 @c arm_controller/ArmController 动态加载本控制器。
 *
 * @note 插件名与其基类在 @c arm_ctrl_plugin.xml 中声明，需与本宏导出的类保持一致。
 * @see arm_controller::ArmController
 * @see arm_ctrl_plugin.xml
 */
PLUGINLIB_EXPORT_CLASS(arm_controller::ArmController, controller_interface::ControllerInterface)
