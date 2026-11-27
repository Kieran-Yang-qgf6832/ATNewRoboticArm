#include "arm_fsm.hpp"

#include "arm_fsm_factory.hpp"
#include "trajectory.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <exception>

#include <rclcpp/duration.hpp>
#include <rclcpp/rclcpp.hpp>

#include <robot_msgs/msg/vector.hpp>

namespace {

constexpr int kMaxArmTrajectoryPoints = 8;

/// 笛卡尔多路点每个路点的值个数：[x, y, z, qx, qy, qz, qw]
constexpr std::size_t kCartesianWaypointDim = 7;

const std::string kIdelStateName = "idel";

/// 角度换算：度 -> 弧度（-std=c++17 下不保证 M_PI 可用）。
constexpr double kDegToRad = 3.14159265358979323846 / 180.0;

/// position-only / position-and-axis 预检中间点上限：单次 IK 最坏约 386 us、
/// 控制周期 2 ms，含终点在内最多 4 次（约 1.54 ms），再多就可能被实时周期卡住。
constexpr int kMaxPrecheckSamples = 3;

/// 消息里位置通过容差的上限（米）：超过它等于「不要求到位」，属于配置错误，
/// clamp 并告警，避免一个手滑的 5.0 让整条轨迹在任何地方都算成功。
constexpr double kMaxPositionPassTolerance = 0.5;

/// 轨迹边界偏差告警阈值（rad，O19）。段末 |终点 − 实测| 或段首 |首点 − 上一帧命令|
/// 超过它，说明这一段根本没跟上目标；只告警、不改变行为。
constexpr double kTrajectoryBoundaryDeviationWarn = 0.1;

/// 补偿后关节限位判定的容差（rad）：与多路点规划一致，只把「明显越界」当越限，
/// 避免浮点噪声把正常解也算成越限。
constexpr double kCartJointLimitSlack = 1e-9;

// ---- idel 力矩脉冲自检的硬上限（docs/bugs/O21）------------------------------------
// 这是「给臂一个已知力矩」的调试通道，宁可限制过头，也不能让手滑的参数把关节推跑。
// 固件位置环等效刚度实测约 2600 N·m/rad：2 N·m 约推开 0.8 mrad（>2 倍位置抖动），
// 0.5 N·m 只有 0.19 mrad，埋在噪声里，所以下限用途有限、上限必须卡死。
/// 单次脉冲的力矩上限（N·m）
constexpr double kMaxTestTorque = 5.0;
/// 单次脉冲的时长上限（秒）：到点必须自动归零
constexpr double kMaxTestPulseDuration = 0.5;
/// 请求有效期（秒）：参数写好后这么久没被 idel 消费（例如中途切走了状态）即作废，
/// 避免「几十秒后突然给了一脚」。
constexpr double kTestTorqueArmTimeout = 30.0;

// load_trajectory_from_message 依赖各 FSM 的 traj 预分配容量不小于最大点数，
// 在订阅回调中复用预分配 buffer（clear + add_point），避免实时路径内重新分配内存。
int model_dof_from_context(std::any ctx) {
    auto* factory = std::any_cast<FSMArmControlFactory*>(ctx);
    if (factory == nullptr || factory->model_ == nullptr) {
        return 0;
    }
    return factory->model_->dof();
}

/**
 * @brief 用 RNEA 在 dq = ddq = 0 下算出重力补偿力矩
 *
 * reset / idel 仅靠 kp 保持位置时，重力静差为 τ_gravity / kp。零位姿下 joint4 的
 * τ 约 1.24 N·m 而 default_kp 只有 10，静差约 0.124 rad，远超 reset_tolerance
 * （0.01 rad），于是复位永远不达标并静默回退 idel（docs/bugs.md O6）。
 *
 * 把重力力矩作为前馈直接补掉，就不必为了压静差把 kp 加到可能振荡的程度。
 * 这与 teach_pendant 用的是同一套机制（同一份模型、同一个 torque 前馈字段）。
 *
 * @note 只读写调用方预分配的 buffer，不做任何内存分配，可在实时路径调用。
 * @return 计算成功返回 true；模型不可用、抛异常或结果非有限值时返回 false，
 *         调用方应退回纯 kp 保持（会有静差，但不会失控）
 */
bool compute_gravity_torque(
    FSMArmControlFactory* factory, std::size_t joint_count, Eigen::VectorXd* joint_pos, const Eigen::VectorXd& zero,
    Eigen::VectorXd* gravity_torque, const char* state_name) {
    const auto count = static_cast<Eigen::Index>(joint_count);
    if (factory == nullptr || factory->model_ == nullptr || factory->node_ == nullptr || joint_pos == nullptr || gravity_torque == nullptr
        || joint_pos->size() != count || zero.size() != count || gravity_torque->size() != count || factory->state_.size() != joint_count) {
        return false;
    }

    for (std::size_t i = 0; i < joint_count; ++i) {
        (*joint_pos)(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    try {
        // dq = ddq = 0 时 RNEA 退化为纯重力力矩。
        if (!factory->model_->inverse_dynamic(*joint_pos, zero, zero, gravity_torque)) {
            RCLCPP_WARN_THROTTLE(
                factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
                "%s: 重力补偿求解失败，本次退回纯 kp 保持（会有重力静差）", state_name);
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000, "%s: 重力补偿抛出异常：%s，本次退回纯 kp 保持", state_name,
            error.what());
        return false;
    }

    if (!gravity_torque->allFinite()) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000, "%s: 重力补偿结果非有限值，本次退回纯 kp 保持", state_name);
        return false;
    }

    return true;
}

/**
 * @brief 锁存当前实测关节角，作为后续「保持」的位置指令
 *
 * 只在**进入状态**时调用（此刻还没有上一帧命令可用）。绝不能每个周期重新读取实测值：
 * 那样位置指令永远等于当前值，位置误差恒为 0，kp 再大也产生不了恢复力，机械臂只剩
 * kd 阻尼，会在重力下缓慢坠落——"保持"名不副实。IDELState 用的就是这种锁存式保持。
 *
 * 轨迹**结束**时不要用本函数，改用 @ref latch_command_position：那里锁存实测会把
 * 累积的跟踪误差变成一帧位置台阶（O19）。
 *
 * @param factory       状态机工厂
 * @param joint_count   关节数
 * @param hold_position 输出：预分配的保持位置缓存
 */
void latch_joint_position(FSMArmControlFactory* factory, std::size_t joint_count, std::vector<float>* hold_position) {
    if (factory == nullptr || hold_position == nullptr || factory->state_.size() != joint_count || hold_position->size() != joint_count) {
        return;
    }

    for (std::size_t i = 0; i < joint_count; ++i) {
        (*hold_position)[i] = factory->state_[i].position;
    }
}

/**
 * @brief 轨迹结束时，把保持位置锁存到「本周期刚下发的命令」（O19）
 *
 * 段末**不能**锁存实测：实测与命令差多少，锁存的那一帧命令就跳多少。实机固件
 * 直接跟着位置目标跑，看到的是「位置目标单帧突变 + 力矩前馈从 RNEA 掉回保持值」，
 * 表现成段末跳一下并伴随一声闷响。锁存命令则参考全程连续，剩下的跟踪误差交给
 * 伺服继续消（这正是「锁存终点而不是实测」的取舍）。
 *
 * 同时报告段末跟踪偏差：选了这个策略之后，没跟上的偏差会变成持续的位置误差，
 * 不打日志它就只是从「一跳」变成「一直偷偷偏在那里」。
 *
 * @param factory       状态机工厂
 * @param joint_count   关节数
 * @param hold_position 输出：预分配的保持位置缓存
 * @param state_name    状态名，仅用于日志
 * @note 必须在**写完本周期命令之后**调用：锁存值取的就是 @c command_。
 */
void latch_command_position(
    FSMArmControlFactory* factory, std::size_t joint_count, std::vector<float>* hold_position, const char* state_name) {
    if (factory == nullptr || hold_position == nullptr || factory->command_.size() != joint_count || hold_position->size() != joint_count
        || factory->state_.size() != joint_count) {
        return;
    }

    float worst             = 0.0f;
    std::size_t worst_index = 0;
    for (std::size_t i = 0; i < joint_count; ++i) {
        (*hold_position)[i]  = factory->command_[i].position;
        const float deviation = std::fabs(factory->state_[i].position - (*hold_position)[i]);
        if (deviation > worst) {
            worst       = deviation;
            worst_index = i;
        }
    }

    if (worst > kTrajectoryBoundaryDeviationWarn && factory->node_ != nullptr) {
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "%s: trajectory finished with %.3f rad tracking deviation at joint%zu; the hold command latches the commanded "
            "endpoint (not the measured position), so this deviation becomes a standing position error",
            state_name != nullptr ? state_name : "?", worst, worst_index + 1);
    }
}

/**
 * @brief 段首：用「上一帧命令」覆盖轨迹首点（O19）
 *
 * 发布者写进来的首点通常是**发送那一刻的实测**，与控制器手里的命令差一个等待期的
 * 塌陷/下垂（实机重力前馈关掉时约 0.09 rad）。直接用它起步，第一帧就是一个位置台阶。
 * 把首点重定基到上一帧命令，参考从上一周期原处接着走，台阶为零，轨迹形状不变。
 *
 * @param factory     状态机工厂
 * @param joint_count 关节数
 * @param traj        已装载好的轨迹（就地改写第一个点）
 * @param state_name  状态名，仅用于日志
 * @note 首点的速度/加速度前馈保持不变，只改位置。
 */
void rebase_first_point_on_last_command(
    FSMArmControlFactory* factory, std::size_t joint_count, Trajectory* traj, const char* state_name) {
    if (factory == nullptr || traj == nullptr || traj->empty() || factory->command_.size() != joint_count) {
        return;
    }

    Point& first = traj->points.front();
    if (first.pos.size() != static_cast<Eigen::Index>(joint_count)) {
        return;
    }

    float worst             = 0.0f;
    std::size_t worst_index = 0;
    for (std::size_t i = 0; i < joint_count; ++i) {
        const auto index      = static_cast<Eigen::Index>(i);
        const float deviation = std::fabs(static_cast<float>(first.pos(index)) - factory->command_[i].position);
        if (deviation > worst) {
            worst       = deviation;
            worst_index = i;
        }
        first.pos(index) = static_cast<double>(factory->command_[i].position);
    }

    if (worst > kTrajectoryBoundaryDeviationWarn && factory->node_ != nullptr) {
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "%s: first trajectory point was %.3f rad away from the last command at joint%zu; the start has been rebased on "
            "the last command to keep the reference continuous",
            state_name != nullptr ? state_name : "?", worst, worst_index + 1);
    }
}

/**
 * @brief 按锁存值下发保持命令
 *
 * 位置指令取锁存值（固定不变），kp 才会产生真实的恢复力。
 *
 * 同时复用重力前馈（docs/bugs.md O7）：只写 torque = 0 时，进入 cart_traj /
 * joint_traj / admittance 后等待轨迹到达的这段时间里，手臂只剩 kp 的刚度，joint4
 * 会按 τ/kp 塌陷约 0.089 rad（5.1°）——笛卡尔运动的起点因此不是指令要求的位姿，
 * 而且没有任何提示。O6 只给 reset / idel 补了前馈，这里补上同一根因的另一条路径。
 *
 * @param factory       状态机工厂
 * @param joint_count   关节数
 * @param hold_position 锁存的目标位置
 * @param default_kp    位置增益
 * @param default_kd    速度增益
 * @param gravity       保持路径共用的重力前馈；nullptr 表示不做补偿（torque = 0）
 * @param state_name    状态名，仅用于补偿失败的日志
 */
void write_hold_command(
    FSMArmControlFactory* factory, std::size_t joint_count, const std::vector<float>& hold_position, const std::vector<float>& default_kp,
    const std::vector<float>& default_kd, HoldGravityFeedforward* gravity, const char* state_name) {
    if (factory == nullptr || factory->command_.size() != joint_count || hold_position.size() != joint_count
        || default_kp.size() != joint_count || default_kd.size() != joint_count) {
        return;
    }

    const bool gravity_ok = gravity != nullptr && gravity->refresh(factory, joint_count, state_name);

    for (std::size_t i = 0; i < joint_count; ++i) {
        auto& command    = factory->command_[i];
        command.position = hold_position[i];
        command.velocity = 0.0f;
        command.torque   = gravity_ok ? gravity->torque(i) : 0.0f;
        command.kp       = default_kp[i];
        command.kd       = default_kd[i];
        command.ki       = 0.0f;
    }
}

void load_default_gains(
    FSMArmControlFactory* factory, std::size_t joint_count, std::vector<double>* default_kp_param, std::vector<double>* default_kd_param,
    std::vector<float>* default_kp, std::vector<float>* default_kd) {
    if (factory == nullptr || factory->node_ == nullptr || default_kp_param == nullptr || default_kd_param == nullptr
        || default_kp == nullptr || default_kd == nullptr) {
        return;
    }

    factory->node_->get_parameter("default_kp", *default_kp_param);
    factory->node_->get_parameter("default_kd", *default_kd_param);

    const std::size_t param_capacity = std::max({joint_count, default_kp_param->size(), default_kd_param->size()});
    default_kp_param->reserve(param_capacity);
    default_kd_param->reserve(param_capacity);
    default_kp->resize(joint_count);
    default_kd->resize(joint_count);
    for (std::size_t i = 0; i < joint_count; ++i) {
        (*default_kp)[i] = i < default_kp_param->size() ? static_cast<float>((*default_kp_param)[i]) : 0.0f;
        (*default_kd)[i] = i < default_kd_param->size() ? static_cast<float>((*default_kd_param)[i]) : 0.0f;
    }
}

bool trajectory_finished(const Trajectory& traj, const rclcpp::Time& start_time, const rclcpp::Time& time) {
    // points 是预分配的定长池，不能直接取 points.back()/points.empty()；
    // 必须通过 Trajectory 的 size()/back() 接口按实际已加入的点数（index）判断。
    return !traj.empty() && (time - start_time) >= traj.back().time;
}

bool load_trajectory_from_message(
    const std::vector<robot_msgs::msg::Vector>& points, const std::vector<float>& seconds, std::size_t dof, Trajectory* traj) {
    if (traj == nullptr || points.empty() || seconds.size() != points.size() || points.size() > traj->capacity()) {
        return false;
    }

    for (const auto& point : points) {
        if (point.pos.size() != dof || (!point.vel.empty() && point.vel.size() != dof) || (!point.acc.empty() && point.acc.size() != dof)) {
            return false;
        }
    }

    traj->clear();
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (seconds[i] < 0.0f || !std::isfinite(seconds[i])) {
            return false;
        }
        if (!traj->add_point(points[i].pos, points[i].vel, points[i].acc, rclcpp::Duration(std::chrono::duration<double>(seconds[i])))) {
            return false;
        }
    }
    return !traj->empty();
}

/**
 * @brief 解析多路点 C3 轨迹的每关节限位（构造阶段调用一次）
 *
 * 长度规则与 controller on_init 的日志口径一致：长度 1 = 全部关节广播，长度 = 关节数
 * = 逐关节，其它长度退回内部默认值（不在此处打日志，真正的生效值由控制器打）。
 * @param model_upper 非 nullptr 时逐关节取 min（用于速度与 URDF 的 upper_joint_vel 对齐）
 */
Eigen::VectorXd resolve_waypoint_limit(
    FSMArmControlFactory* factory, std::size_t joint_count, const char* name, double fallback, const Eigen::VectorXd* model_upper) {
    const auto count         = static_cast<Eigen::Index>(joint_count);
    Eigen::VectorXd result   = Eigen::VectorXd::Constant(count, fallback);
    if (factory == nullptr || factory->node_ == nullptr || joint_count == 0) {
        return result;
    }

    std::vector<double> values;
    factory->node_->get_parameter(name, values);
    if (values.size() == 1) {
        result.setConstant(count, values.front());
    } else if (values.size() == joint_count) {
        for (std::size_t i = 0; i < joint_count; ++i) {
            result(static_cast<Eigen::Index>(i)) = values[i];
        }
    } else {
        return result;
    }

    if (model_upper != nullptr && model_upper->size() == count) {
        for (Eigen::Index i = 0; i < count; ++i) {
            result(i) = std::min(result(i), (*model_upper)(i));
        }
    }
    return result;
}

/**
 * @brief 单位四元数 -> 旋转向量，语义与 tasks 包 quaternion_to_rotation_vector 一致
 *
 * w 先翻到 >= 0，转角 ∈ [0, π]；模长 < 1e-6 视为非法输入。
 */
bool quaternion_to_rotation_vector(double x, double y, double z, double w, Eigen::VectorXd* rotation_vector) {
    if (rotation_vector == nullptr || rotation_vector->size() != 3) {
        return false;
    }

    const double norm = std::sqrt(x * x + y * y + z * z + w * w);
    if (!std::isfinite(norm) || norm < 1e-6) {
        return false;
    }
    x /= norm;
    y /= norm;
    z /= norm;
    w /= norm;

    if (w < 0.0) {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }
    w = std::clamp(w, -1.0, 1.0);

    const double half_angle = std::acos(w);
    const double sin_half   = std::sin(half_angle);
    if (std::abs(sin_half) < 1e-12) {
        rotation_vector->setZero();
        return true;
    }

    const double scale = 2.0 * half_angle / sin_half;
    (*rotation_vector)(0) = scale * x;
    (*rotation_vector)(1) = scale * y;
    (*rotation_vector)(2) = scale * z;
    return true;
}

} // namespace

void HoldGravityFeedforward::initialize(FSMArmControlFactory* factory, std::size_t joint_count, const char* state_name) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    // 只在构造阶段读参数与分配内存，run() 里不再碰参数（实时约束）。
    bool gravity_compensation_param       = true;
    const bool gravity_compensation_found = factory->node_->get_parameter("gravity_compensation", gravity_compensation_param);
    enabled_                              = gravity_compensation_param;

    double gravity_scale_param = 1.0;
    factory->node_->get_parameter("gravity_compensation_scale", gravity_scale_param);
    // 参数回调已经拒绝越界值；这里再夹一次，防止直接改 YAML 绕过校验。
    scale_ = std::clamp(gravity_scale_param, 0.0, 1.0);

    RCLCPP_INFO(
        factory->node_->get_logger(), "%s: gravity_compensation=%s scale=%.3f (param found=%s)", state_name != nullptr ? state_name : "?",
        enabled_ ? "true" : "false", scale_, gravity_compensation_found ? "yes" : "no");

    const auto dof = static_cast<Eigen::Index>(joint_count);
    joint_pos_.resize(dof);
    zero_.setZero(dof);
    torque_.resize(dof);
    available_ = false;
}

bool HoldGravityFeedforward::refresh(FSMArmControlFactory* factory, std::size_t joint_count, const char* state_name) {
    if (!enabled_ || factory == nullptr) {
        available_ = false;
        return false;
    }
    available_ = compute_gravity_torque(factory, joint_count, &joint_pos_, zero_, &torque_, state_name);
    return available_;
}

float HoldGravityFeedforward::torque(std::size_t index) const {
    if (!available_ || index >= static_cast<std::size_t>(torque_.size())) {
        return 0.0f;
    }
    return static_cast<float>(torque_(static_cast<Eigen::Index>(index)) * scale_);
}

void AdmittanceState::load_admittance_parameters(const char* name, const Eigen::VectorXd& fallback, Eigen::VectorXd& destination) {
    if (factory == nullptr || factory->node_ == nullptr || name == nullptr || destination.size() != fallback.size()) {
        return;
    }

    std::vector<double> values;
    factory->node_->get_parameter(name, values);
    for (Eigen::Index i = 0; i < destination.size(); ++i) {
        destination(i) = i < static_cast<Eigen::Index>(values.size()) ? values[static_cast<std::size_t>(i)] : fallback(i);
    }
}

IDELState::IDELState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    std::vector<std::string> joints;
    factory->node_->get_parameter("joints", joints);
    joint_count_ = joints.size();
    factory->node_->get_parameter("default_kp", default_kp_param_);
    factory->node_->get_parameter("default_kd", default_kd_param_);

    const std::size_t param_capacity = std::max({joint_count_, default_kp_param_.size(), default_kd_param_.size()});
    default_kp_param_.reserve(param_capacity);
    default_kd_param_.reserve(param_capacity);
    hold_position_.resize(joint_count_);
    default_kp_.resize(joint_count_);
    default_kd_.resize(joint_count_);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        default_kp_[i] = i < default_kp_param_.size() ? static_cast<float>(default_kp_param_[i]) : 0.0f;
        default_kd_[i] = i < default_kd_param_.size() ? static_cast<float>(default_kd_param_[i]) : 0.0f;
    }

    // 重力补偿：只在构造阶段读参数与分配内存，run() 里不再碰参数（实时约束）。
    gravity_.initialize(factory, joint_count_, name.c_str());
}

bool IDELState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    // 重力前馈：只靠 kp 保持时静差为 τ/kp，零位姿下 joint4 会偏出 0.1 rad 以上（O6）。
    gravity_.refresh(factory, joint_count_, fsm_name_.c_str());

    for (std::size_t i = 0; i < hold_position_.size(); ++i) {
        hold_position_[i] = factory->state_[i].position;
        auto& command     = factory->command_[i];
        command.position  = hold_position_[i];
        command.velocity  = 0.0f;
        command.torque    = gravity_.torque(i);
        command.kp        = default_kp_[i];
        command.kd        = default_kd_[i];
        command.ki        = 0.0f;                                // 只要i的值改变，底层会立即清空积分项
    }

    return true;
}

bool IDELState::exit(const std::string& next_state) {
    (void)next_state;
    // 脉冲只在 idel 输出：离开时清掉局部状态，轨迹态不会带着脉冲跑（docs/bugs/O21）。
    test_pulse_active_   = false;
    test_pulse_value_    = 0.0f;
    test_pulse_duration_ = 0.0;
    return true;
}

const std::string& IDELState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty()) { // 允许切换到任何状态
        return fsm_name_;
    }

    return factory->exp_state_name;
}

bool IDELState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->command_.size() != joint_count_) {
        return false;
    }

    // 重力前馈：只靠 kp 保持时静差为 τ/kp，零位姿下 joint4 会偏出 0.1 rad 以上（O6）。
    gravity_.refresh(factory, joint_count_, fsm_name_.c_str());

    // 一次性力矩脉冲自检（docs/bugs/O21）：先更新，脉冲到点后本周期即回到保持值。
    update_test_torque_pulse(time);

    for (std::size_t i = 0; i < hold_position_.size(); ++i) {
        auto& command    = factory->command_[i];
        command.position = hold_position_[i];
        command.velocity = 0.0f;
        command.torque   = gravity_.torque(i);
        if (test_pulse_active_ && i == test_pulse_index_) {
            command.torque += test_pulse_value_;
        }
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    return true;
}

void IDELState::update_test_torque_pulse(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    // 脉冲进行中：只判是否到点。到点后立刻清零，本周期写回保持值。
    if (test_pulse_active_) {
        const double elapsed = (time - test_pulse_start_).seconds();
        if (elapsed < test_pulse_duration_) {
            return;
        }
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "idel test torque pulse finished: joint%zu %+.3f N·m for %.0f ms (elapsed %.3f s); back to the hold value",
            test_pulse_index_ + 1, static_cast<double>(test_pulse_value_), test_pulse_duration_ * 1e3, elapsed);
        test_pulse_active_   = false;
        test_pulse_value_    = 0.0f;
        test_pulse_duration_ = 0.0;
        factory->test_torque.value.store(0.0, std::memory_order_relaxed);
        factory->test_torque.duration.store(0.0, std::memory_order_relaxed);
        return;
    }

    const int joint = factory->test_torque.joint.load(std::memory_order_relaxed);
    if (joint <= 0) {
        return; // 没有请求
    }
    const double value    = factory->test_torque.value.load(std::memory_order_relaxed);
    const double duration = factory->test_torque.duration.load(std::memory_order_relaxed);
    const int64_t armed   = factory->test_torque.armed_ns.load(std::memory_order_relaxed);

    // 三个参数可能分三次写进来：任何一项还没就位就继续等，不报错。
    if (!std::isfinite(value) || value == 0.0 || !std::isfinite(duration) || duration <= 0.0) {
        return;
    }

    // 过期作废：参数写好后隔很久才切回 idel 时，绝不能再给一脚（docs/bugs/O21）。
    const double armed_age = static_cast<double>(time.nanoseconds() - armed) * 1e-9;
    if (armed <= 0 || std::fabs(armed_age) > kTestTorqueArmTimeout) {
        factory->test_torque.joint.store(0, std::memory_order_relaxed);
        factory->test_torque.armed_ns.store(0, std::memory_order_relaxed);
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "idel test torque request discarded: armed %.1f s ago (limit %.0f s); set test_torque_joint again to re-arm",
            armed_age, kTestTorqueArmTimeout);
        return;
    }

    if (static_cast<std::size_t>(joint) > joint_count_ || std::fabs(value) > kMaxTestTorque
        || duration > kMaxTestPulseDuration) {
        factory->test_torque.joint.store(0, std::memory_order_relaxed);
        factory->test_torque.armed_ns.store(0, std::memory_order_relaxed);
        RCLCPP_ERROR(
            factory->node_->get_logger(),
            "idel test torque request rejected: joint=%d (max %zu), |value|=%.3f N·m (max %.1f), duration=%.3f s (max %.1f)",
            joint, joint_count_, std::fabs(value), kMaxTestTorque, duration, kMaxTestPulseDuration);
        return;
    }

    // 消费请求：joint 清零代表「已取走」，value/duration 留到脉冲结束时再清。
    factory->test_torque.joint.store(0, std::memory_order_relaxed);
    test_pulse_active_   = true;
    test_pulse_index_    = static_cast<std::size_t>(joint - 1);
    test_pulse_value_    = static_cast<float>(value);
    test_pulse_duration_ = duration;
    test_pulse_start_    = time;
    RCLCPP_WARN(
        factory->node_->get_logger(),
        "idel test torque pulse: joint%d %+.3f N·m for %.0f ms (URDF sign); watch whether /joint_states q%d moves %s. "
        "This is a deliberate debug pulse — keep the E-stop within reach",
        joint, value, duration * 1e3, joint, value > 0.0 ? "in the positive direction" : "in the negative direction");
}

ResetState::ResetState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    std::vector<std::string> joints;
    factory->node_->get_parameter("joints", joints);
    joint_count_ = joints.size();
    factory->node_->get_parameter("reset_joint_pos", reset_joint_pos_param_);
    factory->node_->get_parameter("default_kp", default_kp_param_);
    factory->node_->get_parameter("default_kd", default_kd_param_);

    const std::size_t param_capacity =
        std::max({joint_count_, reset_joint_pos_param_.size(), default_kp_param_.size(), default_kd_param_.size()});
    reset_joint_pos_param_.reserve(param_capacity);
    default_kp_param_.reserve(param_capacity);
    default_kd_param_.reserve(param_capacity);
    start_joint_pos_.resize(joint_count_);
    reset_joint_pos_.resize(joint_count_);
    default_kp_.resize(joint_count_);
    default_kd_.resize(joint_count_);
    double reset_duration_param  = 3.0;
    double reset_tolerance_param = 0.01;
    double reset_settle_param    = 2.0;
    factory->node_->get_parameter("reset_duration", reset_duration_param);
    factory->node_->get_parameter("reset_tolerance", reset_tolerance_param);
    factory->node_->get_parameter("reset_settle", reset_settle_param);
    reset_duration_  = reset_duration_param > 0.0 ? static_cast<float>(reset_duration_param) : 1.0f;
    reset_tolerance_ = reset_tolerance_param >= 0.0 ? static_cast<float>(reset_tolerance_param) : 0.01f;
    reset_settle_    = reset_settle_param >= 0.0 ? static_cast<float>(reset_settle_param) : 0.0f;
    for (std::size_t i = 0; i < joint_count_; ++i) {
        reset_joint_pos_[i] = i < reset_joint_pos_param_.size() ? static_cast<float>(reset_joint_pos_param_[i]) : 0.0f;
        default_kp_[i]      = i < default_kp_param_.size() ? static_cast<float>(default_kp_param_[i]) : 0.0f;
        default_kd_[i]      = i < default_kd_param_.size() ? static_cast<float>(default_kd_param_[i]) : 0.0f;
    }

    // 重力补偿：只在构造阶段读参数与分配内存，run() 里不再碰参数（实时约束）。
    gravity_.initialize(factory, joint_count_, name.c_str());
}

bool ResetState::enter(const std::string& last_state, const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || last_state != "idel" || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    for (std::size_t i = 0; i < start_joint_pos_.size(); ++i) {
        start_joint_pos_[i] = factory->state_[i].position;
    }

    reset_start_time_ = time;
    progress_         = 0.0f;
    reset_done_       = joint_count_ == 0;
    give_up_warned_   = false;
    return true;
}

bool ResetState::exit(const std::string& next_state) {
    if (factory != nullptr && next_state == "idel") {
        factory->exp_state_name = "idel";
    }
    return next_state == "idel";
}

const std::string& ResetState::check_switch() const {
    if (reset_done_) {
        return kIdelStateName;
    }
    return fsm_name_;
}

bool ResetState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->state_.size() != joint_count_ || factory->command_.size() != joint_count_) {
        return false;
    }

    const float elapsed_s = static_cast<float>((time - reset_start_time_).seconds());
    progress_             = std::min(1.0f, elapsed_s / reset_duration_);

    bool joint_reached = true;
    float max_error    = 0.0f;
    std::size_t worst  = 0;
    // 重力前馈：否则零位姿下 joint4 的静差约 0.124 rad，远超 reset_tolerance，
    // 复位永远不达标，只能静默回退 idel（docs/bugs.md O6）。
    gravity_.refresh(factory, joint_count_, fsm_name_.c_str());
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const float delta          = reset_joint_pos_[i] - start_joint_pos_[i];
        auto& command              = factory->command_[i];
        command.position           = start_joint_pos_[i] + delta * progress_;
        command.velocity           = progress_ < 1.0f ? delta / reset_duration_ : 0.0f;
        command.torque             = gravity_.torque(i);
        command.kp                 = default_kp_[i];
        command.kd                 = default_kd_[i];
        command.ki                 = 0.0f;
        const float position_error = std::fabs(factory->state_[i].position - reset_joint_pos_[i]);
        joint_reached              = joint_reached && position_error <= reset_tolerance_;
        if (position_error > max_error) {
            max_error = position_error;
            worst     = i;
        }
    }

    if (progress_ >= 1.0f && joint_reached) {
        reset_done_ = true;
        return true;
    }

    // 兜底：复位时长结束后再宽限 reset_settle_ 秒仍未全部到位（例如重力静差超过容差），
    // 打一次 WARN 并强制切回 idel，避免 FSM 卡死在 reset 后静默吞掉所有 exp_state 请求。
    if (!reset_done_ && !give_up_warned_ && elapsed_s >= reset_duration_ + reset_settle_) {
        give_up_warned_ = true;
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "reset did not reach the target within %.2f s (reset_duration=%.2f s, reset_settle=%.2f s): max joint "
            "error %.4f rad on joint%zu (tolerance %.4f rad); forcing the switch to idel, check reset_tolerance / "
            "default_kp (gravity sag) if the offset persists",
            elapsed_s, static_cast<double>(reset_duration_), static_cast<double>(reset_settle_), static_cast<double>(max_error), worst + 1,
            static_cast<double>(reset_tolerance_));
        reset_done_ = true;
    }
    return true;
}

CartTrajState::CartTrajState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , point(6)
    , traj(6, static_cast<int>(kMaxArmTrajectoryPoints))
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    joint_count_ = model_dof_from_context(ctx);
    task_dof_    = 6;
    joint_pos_.resize(static_cast<Eigen::Index>(joint_count_));
    torque_.resize(static_cast<Eigen::Index>(joint_count_));
    task_force_.setZero(static_cast<Eigen::Index>(task_dof_));
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);
    hold_position_.resize(joint_count_);
    gravity_.initialize(factory, joint_count_, name.c_str());
    precheck_target_.resize(static_cast<Eigen::Index>(task_dof_));
    precheck_seed_.resize(static_cast<Eigen::Index>(joint_count_));
    precheck_solution_.resize(static_cast<Eigen::Index>(joint_count_));

    // ---- 基座位姿补偿（world 锚定）----
    // 全部在构造期读取：改 YAML 必须重启控制器（C6）。两个开关默认关闭，
    // 关闭时本状态的每一行控制逻辑与改动前完全一致。
    comp_enabled_ = factory->node_->get_parameter("base_comp_enable").as_bool();
    double timeout_seconds     = 0.1;
    double extrapolation_s     = 0.005;
    double freeze_warn_s       = 0.05;
    double freeze_fault_s      = 1.0;
    factory->node_->get_parameter("base_state_timeout", timeout_seconds);
    factory->node_->get_parameter("base_comp_extrapolation_s", extrapolation_s);
    factory->node_->get_parameter("base_comp_freeze_warn_s", freeze_warn_s);
    factory->node_->get_parameter("base_comp_freeze_fault_s", freeze_fault_s);
    factory->node_->get_parameter("cart_traj_ik_iterations", ik_iterations_);
    comp_timeout_ns_      = static_cast<int64_t>(std::llround(std::max(0.0, timeout_seconds) * 1e9));
    comp_extrapolation_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, extrapolation_s) * 1e9));
    comp_freeze_warn_ns_  = static_cast<int64_t>(std::llround(std::max(0.0, freeze_warn_s) * 1e9));
    comp_freeze_fault_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, freeze_fault_s) * 1e9));
    if (ik_iterations_ <= 0) {
        ik_iterations_ = 10;
    }
    if (comp_freeze_fault_ns_ < comp_freeze_warn_ns_) {
        comp_freeze_fault_ns_ = comp_freeze_warn_ns_;
    }
    comp_pose_.setZero(static_cast<Eigen::Index>(task_dof_));
    comp_vel_.setZero(static_cast<Eigen::Index>(task_dof_));
    comp_acc_.setZero(static_cast<Eigen::Index>(task_dof_));
    hold_pose_.setZero(static_cast<Eigen::Index>(task_dof_));
    task_zero_.setZero(static_cast<Eigen::Index>(task_dof_));
    ik_seed_.setZero(static_cast<Eigen::Index>(joint_count_));
    // 诊断快照的向量在构造期定容：实时线程只写元素，不再分配。
    status_snapshot_.feedforward.setZero(static_cast<Eigen::Index>(joint_count_));
    status_snapshot_.slow.setZero(static_cast<Eigen::Index>(joint_count_));

    status_pub_   = factory->node_->create_publisher<robot_msgs::msg::CartTrajStatus>("~/cart_traj_status", rclcpp::QoS(10));
    status_timer_ = factory->node_->create_wall_timer(std::chrono::milliseconds(5), [this]() { publish_status(); });

    RCLCPP_INFO(
        factory->node_->get_logger(),
        "cart_traj: base_comp_enable=%s (timeout %.0f ms, extrapolation %.1f ms, freeze warn/fault %.0f/%.0f ms, "
        "IK iterations %d)",
        comp_enabled_ ? "true" : "false", static_cast<double>(comp_timeout_ns_) / 1e6,
        static_cast<double>(comp_extrapolation_ns_) / 1e6, static_cast<double>(comp_freeze_warn_ns_) / 1e6,
        static_cast<double>(comp_freeze_fault_ns_) / 1e6, ik_iterations_);

    // C6：参数必须在 on_init 里 auto_declare 才能读到；构造期读一次并打出实际生效值。
    position_tolerance_    = factory->node_->get_parameter("pos_move_tolerance").as_double();
    nullspace_weight_      = factory->node_->get_parameter("pos_move_nullspace_weight").as_double();
    precheck_sample_count_ = factory->node_->get_parameter("pos_move_precheck_samples").as_int();
    real_mode_             = factory->node_->get_parameter("real_mode").as_bool();
    allow_constrained_traj_ = factory->node_->get_parameter("allow_constrained_traj").as_bool();
    if (!(position_tolerance_ > 0.0)) {
        position_tolerance_ = 1e-3;
    }
    if (!(nullspace_weight_ > 0.0)) {
        nullspace_weight_ = 0.0;
    }
    // 工具 z 轴角容差：配置单位是度，内部统一用弧度。非法值退回 5°（通过）/ 1°（收敛）。
    // 两档的语义：迭代先按收敛容差走，进入即停；跑完仍未达到时再用通过容差裁决。
    const double axis_tolerance_deg = factory->node_->get_parameter("pos_move_axis_tolerance_deg").as_double();
    axis_tolerance_                 = axis_tolerance_deg > 0.0 ? axis_tolerance_deg * kDegToRad : 5.0 * kDegToRad;
    const double axis_converge_deg  = factory->node_->get_parameter("pos_move_axis_converge_tolerance_deg").as_double();
    axis_converge_tolerance_        = axis_converge_deg > 0.0 ? axis_converge_deg * kDegToRad : kDegToRad;
    if (axis_converge_tolerance_ > axis_tolerance_) {
        // 收敛判据比通过判据还松时没有任何意义（迭代会比验收更早停），clamp 并提示。
        axis_converge_tolerance_ = axis_tolerance_;
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "pos_move_axis_converge_tolerance_deg (%.3g deg) > pos_move_axis_tolerance_deg (%.3g deg); "
            "using the pass tolerance for both",
            axis_converge_deg, axis_tolerance_deg);
    }
    precheck_sample_count_          = std::clamp(precheck_sample_count_, 0, kMaxPrecheckSamples);
    precheck_samples_.resize(static_cast<std::size_t>(kMaxPrecheckSamples));
    for (auto& sample : precheck_samples_) {
        sample.setZero(static_cast<Eigen::Index>(task_dof_));
    }
    posture_reference_.setZero(static_cast<Eigen::Index>(joint_count_));

    // 多路点 C3 轨迹：configure 与限位解析只在构造阶段做一次；订阅回调负责规划，
    // run() 只采样，不再分配内存。首节点（当前实测关节角）之外最多 kMaxArmTrajectoryPoints 个。
    waypoint_traj_.configure(static_cast<int>(joint_count_), static_cast<int>(kMaxArmTrajectoryPoints) + 1);
    const Eigen::VectorXd* urdf_velocity = factory->model_ != nullptr ? &factory->model_->upper_joint_vel() : nullptr;
    waypoint_max_vel_    = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_vel", 1.0, urdf_velocity);
    waypoint_max_acc_    = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_acc", 2.0, nullptr);
    waypoint_max_jerk_   = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_jerk", 10.0, nullptr);
    waypoint_pos_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_vel_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_acc_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_jerk_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_duration_pub_ = factory->node_->create_publisher<std_msgs::msg::Float64>("arm_waypoints_duration", rclcpp::QoS(10));

    RCLCPP_INFO(
        factory->node_->get_logger(),
        "cart constraint: position_tolerance=%.3g m, axis_tolerance=%.3g deg (converge %.3g deg), nullspace_weight=%.3g, "
        "precheck_samples=%d (max %d), real_mode=%s, allow_constrained_traj=%s",
        position_tolerance_, axis_tolerance_ / kDegToRad, axis_converge_tolerance_ / kDegToRad, nullspace_weight_,
        precheck_sample_count_, kMaxPrecheckSamples,
        real_mode_ ? "true" : "false",
        allow_constrained_traj_ ? "true" : "false (position-constrained trajectories disabled)");

    cart_traj_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::CartTrajCmd>(
        "arm_cart_traj", rclcpp::QoS(10), [this](const robot_msgs::msg::CartTrajCmd& msg) {
            // HOLD 相也接受新轨迹：world 保持期间收到下一条目标即重新锚定并执行。
            if (state != TrajPhase::STOP && state != TrajPhase::HOLD) {
                RCLCPP_WARN(
                    factory->node_->get_logger(), "cart_traj: 轨迹正在执行中（阶段=%d），忽略新到的 %zu 点轨迹",
                    static_cast<int>(state), msg.position.size());
                return;
            }
            if (!load_trajectory_from_message(msg.position, msg.seconds, task_dof_, &traj)) {
                RCLCPP_ERROR(
                    factory->node_->get_logger(),
                    "cart_traj: 轨迹装载失败（%zu 点 / %zu 时刻；首点 pos=%zu vel=%zu acc=%zu；任务维=%zu，容量=%zu）",
                    msg.position.size(), msg.seconds.size(), msg.position.empty() ? 0 : msg.position.front().pos.size(),
                    msg.position.empty() ? 0 : msg.position.front().vel.size(),
                    msg.position.empty() ? 0 : msg.position.front().acc.size(), task_dof_, traj.capacity());
                return;
            }
            const bool position_only  = msg.mode == robot_msgs::msg::CartTrajCmd::MODE_POSITION_ONLY;
            const bool tool_axis_only = msg.mode == robot_msgs::msg::CartTrajCmd::MODE_POSITION_AND_TOOL_AXIS;
            const bool constrained    = position_only || tool_axis_only;

            // 位置约束类轨迹（纯位置 3 维与位置 + 工具轴 5 维）的零空间行为与实机不同，
            // 由 allow_constrained_traj 显式控制；默认关闭时在下发前拒绝，而不是悄悄执行。
            // 交给 run() 返回 false，由 update() 统一裁决回 idel。
            reject_constrained_traj_ = constrained && !allow_constrained_traj_;

            if (position_only) {
                pose_mode_ = PoseMode::kPositionOnly;
            } else if (tool_axis_only) {
                pose_mode_ = PoseMode::kPositionAndToolAxis;
            } else {
                pose_mode_ = PoseMode::kFullPose;
            }
            factory->task_map_->set_pose_mode(pose_mode_);

            // 位置**通过**容差由消息按轨迹下发：收敛判据仍是 pos_move_tolerance，
            // 跑完未收敛时用它裁决「停在最近可达位姿算不算成功」。0 / 非法值 = 严格。
            double position_pass = msg.position_pass_tolerance;
            if (!std::isfinite(position_pass) || position_pass < 0.0) {
                position_pass = 0.0;
            } else if (position_pass > kMaxPositionPassTolerance) {
                RCLCPP_WARN(
                    factory->node_->get_logger(),
                    "CartTrajCmd.position_pass_tolerance=%.3f m exceeds the %.1f m limit; clamped", position_pass,
                    kMaxPositionPassTolerance);
                position_pass = kMaxPositionPassTolerance;
            }
            position_pass_tolerance_ = constrained ? position_pass : 0.0;

            // 分离判据只在位置约束类轨迹启用；6 维位姿用默认混合范数。
            // 第 2 个参数是迭代停止用的收敛容差，第 4/5 个是跑完后的放宽通过容差，别写反。
            factory->arm_solve_->set_solve_options(
                constrained ? position_tolerance_ : 0.0, tool_axis_only ? axis_converge_tolerance_ : 0.0,
                constrained ? nullspace_weight_ : 0.0, tool_axis_only ? axis_tolerance_ : 0.0, position_pass_tolerance_);

            // 终点沿用 6 维消息契约；投影由映射层按当前模式完成。
            const auto& final_waypoint = msg.position.back().pos;
            for (Eigen::Index row = 0; row < precheck_target_.size(); ++row) {
                precheck_target_(row) = final_waypoint[static_cast<std::size_t>(row)];
            }

            // 位置约束类轨迹的绝对目标可能离起点很远，额外等分采样中间位姿
            // （6 维一起插值；纯位置模式下旋转分量会被映射层忽略）。
            precheck_count_ = 0;
            if (constrained && precheck_sample_count_ > 0) {
                const auto& first_waypoint = msg.position.front().pos;
                for (int i = 0; i < precheck_sample_count_; ++i) {
                    const double s = static_cast<double>(i + 1) / (precheck_sample_count_ + 1);
                    for (Eigen::Index row = 0; row < precheck_target_.size(); ++row) {
                        const auto index = static_cast<std::size_t>(row);
                        precheck_samples_[static_cast<std::size_t>(i)](row) =
                            first_waypoint[index] + s * (final_waypoint[index] - first_waypoint[index]);
                    }
                }
                precheck_count_ = precheck_sample_count_;
            }
            precheck_pending_ = true;

            // 启动推迟到 run()：补偿开启时要先等第一帧基座样本并建立 world 锚点，
            // 锚点与轨迹时钟必须同一拍建立，否则首点目标会带一个基座位移的偏差。
            RCLCPP_INFO(
                factory->node_->get_logger(), "cart_traj: 收到轨迹 %zu 点 / %.2f s（mode=%u，补偿%s）",
                msg.position.size(), msg.seconds.empty() ? 0.0 : static_cast<double>(msg.seconds.back()),
                static_cast<unsigned>(msg.mode), comp_enabled_ ? "开启" : "关闭");
            start_pending_ = true;
            start_wait_ns_ = factory->node_->get_clock()->now().nanoseconds();
            state          = TrajPhase::MOVING;
        });

    waypoint_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::WaypointTrajCmd>(
        "arm_cart_waypoints", rclcpp::QoS(10),
        [this](const robot_msgs::msg::WaypointTrajCmd& msg) { on_waypoint_command(msg); });
}

bool CartTrajState::check_target_reachable(const Eigen::VectorXd& target, double* residual) {
    if (factory == nullptr || factory->arm_solve_ == nullptr || residual == nullptr) {
        return false;
    }

    // 用当前实测关节角作初值：终点通常离当前位姿不远，这个初值比零位形好得多。
    for (std::size_t i = 0; i < joint_count_; ++i) {
        precheck_seed_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    precheck_solution_ = precheck_seed_;
    if (!factory->arm_solve_->inverse_kinamic(target, &precheck_solution_) || !precheck_solution_.allFinite()) {
        *residual = factory->arm_solve_->last_ik_error_norm();
        return false;
    }

    *residual = 0.0;
    return true;
}

void CartTrajState::on_waypoint_command(const robot_msgs::msg::WaypointTrajCmd& msg) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->arm_solve_ == nullptr
        || (state != TrajPhase::STOP && state != TrajPhase::HOLD)) {
        return;
    }

    const auto& logger          = factory->node_->get_logger();
    const auto publish_duration = [this](double seconds) {
        if (!waypoint_duration_pub_) {
            return;
        }
        std_msgs::msg::Float64 message;
        message.data = seconds;
        waypoint_duration_pub_->publish(message);
    };

    if (msg.space != robot_msgs::msg::WaypointTrajCmd::SPACE_CARTESIAN) {
        RCLCPP_ERROR(logger, "arm_cart_waypoints expects space=SPACE_CARTESIAN(1), got %u; ignored", static_cast<unsigned>(msg.space));
        return;
    }

    // 实机 5 自由度、位置约束类轨迹未在真机验证：由 allow_constrained_traj 显式控制。
    if (!allow_constrained_traj_) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(
            logger, "Cartesian waypoint trajectory REJECTED before any motion: allow_constrained_traj=false "
                    "(5-DOF hardware, not validated)");
        publish_duration(0.0);
        return;
    }

    const std::size_t user_count = msg.waypoints.size();
    if (user_count < 1 || user_count > static_cast<std::size_t>(kMaxArmTrajectoryPoints)) {
        RCLCPP_ERROR(logger, "Cartesian waypoint trajectory expects 1..%d waypoints, got %zu; ignored", kMaxArmTrajectoryPoints, user_count);
        return;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        const auto& waypoint = msg.waypoints[i];
        if (waypoint.pos.size() != kCartesianWaypointDim) {
            RCLCPP_ERROR(
                logger, "Cartesian waypoint %zu has %zu values, expected %zu ([x,y,z,qx,qy,qz,qw]); ignored", i + 1, waypoint.pos.size(),
                kCartesianWaypointDim);
            return;
        }
        for (const float value : waypoint.pos) {
            if (!std::isfinite(value)) {
                RCLCPP_ERROR(logger, "Cartesian waypoint %zu contains a non-finite value; ignored", i + 1);
                return;
            }
        }
    }

    // 6 维完整位姿逆解：清掉可能残留的位置约束模式与零空间偏好。
    pose_mode_ = PoseMode::kFullPose;
    factory->task_map_->set_pose_mode(pose_mode_);
    factory->arm_solve_->set_solve_options(0.0, 0.0, 0.0);

    const auto odo               = static_cast<Eigen::Index>(joint_count_);
    const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
    const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
    const bool have_limits       = lower.size() == odo && upper.size() == odo;

    // 起点必须是合法状态：仿真若在控制器激活前跌落/撞限位，实测关节可能已经越界。
    // 此时逆解种子和首节点都不可信，直接拒绝而不是让规划器带病规划。
    if (have_limits) {
        for (Eigen::Index j = 0; j < odo; ++j) {
            const double measured = factory->state_[static_cast<std::size_t>(j)].position;
            if (measured < lower(j) - 1e-6 || measured > upper(j) + 1e-6) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger,
                    "Cartesian waypoint trajectory REJECTED: measured joint%ld = %.6f rad is outside the model limit "
                    "[%.6f, %.6f]; reset the arm before planning",
                    static_cast<long>(j + 1), measured, lower(j), upper(j));
                publish_duration(0.0);
                return;
            }
        }
    }

    std::vector<Eigen::VectorXd> joint_waypoints(user_count, Eigen::VectorXd::Zero(odo));
    Eigen::VectorXd seed(odo);
    for (Eigen::Index i = 0; i < odo; ++i) {
        seed(i) = factory->state_[static_cast<std::size_t>(i)].position;
    }

    Eigen::VectorXd target = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(task_dof_));
    Eigen::VectorXd rotation(3);
    try {
        for (std::size_t i = 0; i < user_count; ++i) {
            const auto& values = msg.waypoints[i].pos;
            target(0)          = values[0];
            target(1)          = values[1];
            target(2)          = values[2];
            if (!quaternion_to_rotation_vector(values[3], values[4], values[5], values[6], &rotation)) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(logger, "Cartesian waypoint trajectory: waypoint %zu has an invalid quaternion; rejected", i + 1);
                publish_duration(0.0);
                return;
            }
            target(3) = rotation(0);
            target(4) = rotation(1);
            target(5) = rotation(2);

            Eigen::VectorXd solution = seed;
            if (!factory->arm_solve_->inverse_kinamic(target, &solution) || solution.size() != odo || !solution.allFinite()) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger,
                    "Cartesian waypoint trajectory: inverse kinematics failed at waypoint %zu (ik_err=%.3e); rejected before any motion",
                    i + 1, factory->arm_solve_->last_ik_error_norm());
                publish_duration(0.0);
                return;
            }
            if (have_limits) {
                for (Eigen::Index j = 0; j < odo; ++j) {
                    const double q = solution(j);
                    if (q < lower(j) - 1e-9 || q > upper(j) + 1e-9) {
                        waypoint_plan_failed_ = true;
                        RCLCPP_ERROR(
                            logger,
                            "Cartesian waypoint trajectory: waypoint %zu solves outside joint limits on joint%ld (%.6f rad, limits "
                            "[%.6f, %.6f]); rejected",
                            i + 1, static_cast<long>(j + 1), q, lower(j), upper(j));
                        publish_duration(0.0);
                        return;
                    }
                }
            }
            joint_waypoints[i] = solution;
            seed               = solution;
            // 逐点打印逆解，便于排查「路点不一致/分支跳变」导致的规划过冲（O16 的调试入口）。
            RCLCPP_INFO(
                logger, "Cartesian waypoint %zu/%zu IK: [%.6f, %.6f, %.6f, %.6f, %.6f, %.6f]", i + 1, user_count, solution(0),
                solution(1), solution(2), solution(3), solution(4), solution(5));
        }
    } catch (const std::exception& error) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(logger, "Cartesian waypoint trajectory: inverse kinematics threw: %s; rejected", error.what());
        publish_duration(0.0);
        return;
    }

    // 首节点自动补当前实测关节角，保证轨迹从当前位置起步。
    std::vector<Eigen::VectorXd> nodes(user_count + 1, Eigen::VectorXd::Zero(odo));
    for (Eigen::Index i = 0; i < odo; ++i) {
        nodes[0](i) = factory->state_[static_cast<std::size_t>(i)].position;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        nodes[i + 1] = joint_waypoints[i];
    }

    const WaypointTrajectory::Limits limits{waypoint_max_vel_, waypoint_max_acc_, waypoint_max_jerk_};
    std::string error;
    if (!waypoint_traj_.plan(nodes, limits, msg.total_duration, lower, upper, &error)) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(logger, "Cartesian waypoint trajectory planning failed: %s", error.c_str());
        publish_duration(0.0);
        return;
    }

    publish_duration(waypoint_traj_.duration());
    // 多路点是关节空间 C3 规划，不做基座补偿：清掉可能挂起的锚定请求与前馈通道，
    // 避免「等锚定的笛卡尔轨迹」和「正在跑的关节轨迹」同时存在。
    start_pending_ = false;
    comp_active_   = false;
    traj.stop();
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    traj_start_time_ = factory->node_->get_clock()->now();
    waypoint_active_ = true;
    state            = TrajPhase::MOVING;
}

bool CartTrajState::run_waypoint_motion(const rclcpp::Time& time) {
    // 多路点是关节空间 C3 规划，本轮不做基座位姿补偿：明确对外报告 comp_active=false。
    // 不这样做，任务层会沿用上一条流式轨迹留下的「补偿中」，用 world 系判据去验收一条
    // 按基座系执行的轨迹，结果必然判失败。
    cache_status(time, false, false, false, 0.0, false, 0);

    const auto dof       = static_cast<Eigen::Index>(joint_count_);
    const double elapsed = (time - traj_start_time_).seconds();
    if (!waypoint_traj_.sample(elapsed, &waypoint_pos_, &waypoint_vel_, &waypoint_acc_, &waypoint_jerk_)
        || waypoint_pos_.size() != dof || waypoint_vel_.size() != dof || waypoint_acc_.size() != dof || !waypoint_pos_.allFinite()
        || !waypoint_vel_.allFinite() || !waypoint_acc_.allFinite()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory sampling");
        return false;
    }

    try {
        if (!factory->model_->inverse_dynamic(waypoint_pos_, waypoint_vel_, waypoint_acc_, &torque_) || torque_.size() != dof
            || !torque_.allFinite()) {
            waypoint_active_ = false;
            state            = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("waypoint trajectory inverse dynamics");
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "waypoint trajectory inverse dynamics failed: %s",
            error.what());
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory inverse dynamics");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index    = static_cast<Eigen::Index>(i);
        auto& command       = factory->command_[i];
        command.position    = static_cast<float>(waypoint_pos_(index));
        command.velocity    = static_cast<float>(waypoint_vel_(index));
        command.torque      = static_cast<float>(torque_(index));
        command.kp          = default_kp_[i];
        command.kd          = default_kd_[i];
        command.ki          = 0.0f;
    }

    if (elapsed >= waypoint_traj_.duration()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
        latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
    }
    return true;
}

bool CartTrajState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || default_kp_.size() != joint_count_ || default_kd_.size() != joint_count_) {
        return false;
    }

    state = TrajPhase::STOP;
    traj.stop();
    // 多路点轨迹不跨状态保留：清标志后 waypoint_traj_ 不会被采样。
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    // 补偿状态不跨状态保留：锚点、冻结时长、计数全部归零，下一次轨迹重新锚定。
    start_pending_      = false;
    comp_active_        = false;
    compensator_.reset();
    freeze_offset_ns_   = 0;
    frozen_since_ns_    = 0;
    ik_failure_count_   = 0;
    limit_reject_count_ = 0;
    ik_seed_valid_      = false;
    hold_pose_.setZero();
    last_base_ = BaseMotionSample{};
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    // 从任何状态切入都恢复 6 维默认模式，避免上一条位置约束轨迹的映射设置
    // 泄露到别的也用 IK 的状态。新轨迹的 mode 会由订阅回调重新设置。
    pose_mode_ = PoseMode::kFullPose;
    factory->task_map_->set_pose_mode(pose_mode_);
    factory->arm_solve_->set_solve_options(0.0, 0.0, 0.0);
    factory->arm_solve_->clear_posture_reference();
    // 进入时锁存一次当前位置。保持命令必须基于固定目标：若每个周期重新读取实测值，
    // 位置误差恒为 0，kp 再大也不产生恢复力，机械臂会在重力下缓慢坠落。
    latch_joint_position(factory, joint_count_, &hold_position_);
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    return true;
}

bool CartTrajState::exit(const std::string& next_state) {
    (void)next_state;
    traj.stop();
    state                 = TrajPhase::STOP;
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    // 补偿的现场全部清掉；迭代上限是求解器实例状态，不恢复会压到别的状态。
    start_pending_      = false;
    comp_active_        = false;
    compensator_.reset();
    freeze_offset_ns_   = 0;
    frozen_since_ns_    = 0;
    ik_seed_valid_      = false;
    if (factory != nullptr) {
        if (factory->arm_solve_ != nullptr) {
            factory->arm_solve_->set_iteration_limit(0);
        }
        for (auto& value : factory->base_ff_torque_) {
            value = 0.0f;
        }
        factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    }
    // 清掉未消费的预检请求：否则下一次进入本状态时会用到旧轨迹的途经点做预检。
    precheck_pending_        = false;
    precheck_count_          = 0;
    reject_constrained_traj_ = false;
    pose_mode_               = PoseMode::kFullPose;
    factory->task_map_->set_pose_mode(pose_mode_);
    factory->arm_solve_->set_solve_options(0.0, 0.0, 0.0);
    factory->arm_solve_->clear_posture_reference();
    return true;
}

const std::string& CartTrajState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty() || factory->exp_state_name == fsm_name_) {
        return fsm_name_;
    }
    // 运动中允许被 idel 打断：exit() 会停掉轨迹，IDELState::enter() 再锁存当前位姿并
    // 保持——这就是「停止」的语义（tasks 的 joint_console stop 依赖它）。
    // 其余目标仍要求轨迹走完（STOP）才切换，避免中途直接跳进另一条轨迹。
    // HOLD 相也允许切走：world 保持没有完成语义，等到 exp_state 改变才退出会卡住序列。
    if (state != TrajPhase::MOVING || factory->exp_state_name == kIdelStateName) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool CartTrajState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    if (waypoint_plan_failed_) {
        // 规划失败由 update() 统一切回 idel；这里只清标志并报告故障阶段。
        waypoint_plan_failed_ = false;
        state                 = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory planning");
        return false;
    }

    if (state == TrajPhase::STOP) {
        write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
        return true;
    }

    if (waypoint_active_) {
        return run_waypoint_motion(time);
    }

    // 位置约束类轨迹（纯位置 / 位置 + 工具轴）：在下发任何运动指令之前拒绝。
    // 返回 false 交给 ArmController::update() 统一裁决（写保持命令 + 切回 idel），
    // 与逆解失败走同一条失效安全路径。
    if (reject_constrained_traj_) {
        reject_constrained_traj_ = false;
        state                    = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("position-constrained trajectory rejected (allow_constrained_traj=false)");
        RCLCPP_ERROR(
            factory->node_->get_logger(), "position-constrained trajectory REJECTED before any motion: "
                                          "allow_constrained_traj=false (5-DOF hardware, not validated)");
        return false;
    }

    // 下发前可达性预检（docs/bugs.md O2）：在**下发任何运动指令之前**确认整条轨迹可达。
    // 不做这一步时，手臂会先沿轨迹一路走到工作空间边界（实测末端走约 0.40 m），
    // 再因逆解失败中止——那时运动已经发生，安全语义上已经晚了。
    if (precheck_pending_) {
        precheck_pending_ = false;

        // 每条轨迹只设一次：参考位形取轨迹开始时的实测关节角，跨所有控制周期复用。
        // 若跟着每周期重置，偏好就退化成「偏好当前位形」，抑制不了累积姿态漂移。
        if (pose_mode_ == PoseMode::kPositionOnly || pose_mode_ == PoseMode::kPositionAndToolAxis) {
            for (std::size_t i = 0; i < joint_count_; ++i) {
                posture_reference_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
            }
            factory->arm_solve_->set_posture_reference(posture_reference_);
        } else {
            factory->arm_solve_->clear_posture_reference();
        }

        // 6 维轨迹只查终点；位置约束类轨迹再查若干等分中间点。预检沿用与执行相同的
        // 映射模式与容差，否则「终点可达」的结论会是另一种任务空间的结论。
        double residual = 0.0;
        bool reachable  = check_target_reachable(precheck_target_, &residual);
        // 只记录**终点**的解算状态：中间采样点的结果会在循环里覆盖 last_ik_*，
        // 用它们判断「是否靠放宽容差通过」会拿到最后一个采样点的结论。
        const bool relaxed_axis     = factory->arm_solve_->last_ik_used_relaxed_axis();
        const bool relaxed_position = factory->arm_solve_->last_ik_used_relaxed_position();
        const double relaxed_axis_deg    = factory->arm_solve_->last_ik_axis_error_norm() / kDegToRad;
        const double relaxed_position_m  = factory->arm_solve_->last_ik_position_error_norm();
        // 位置通过容差 0 表示「与收敛判据相同」，日志里统一打印实际生效值。
        const double position_pass_m = position_pass_tolerance_ > position_tolerance_ ? position_pass_tolerance_ : position_tolerance_;
        for (int i = 0; reachable && i < precheck_count_; ++i) {
            reachable = check_target_reachable(precheck_samples_[static_cast<std::size_t>(i)], &residual);
        }
        if (!reachable && comp_enabled_) {
            // 补偿开启时预检降级为告警：目标随基座漂移后这条结论会过期，
            // 不可达改由运行期的冻结退化兜底，而不是在下发前拒绝整条轨迹。
            RCLCPP_WARN(
                factory->node_->get_logger(),
                "base_comp: reachability pre-check failed (residual %.6f); continuing — an unreachable target will "
                "freeze the trajectory at run time",
                residual);
        } else if (!reachable) {
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Cartesian target reachability pre-check");

            // 残余与判据的单位随模式变化：6 维是「米+弧度」混合范数，position-only 是
            // 纯位置米数，position-and-axis 是位置（米）+ 工具 z 轴角（度）两项。
            // 日志里必须写清楚（docs/bugs.md 的教训）。
            const bool position_only  = pose_mode_ == PoseMode::kPositionOnly;
            const bool tool_axis_only = pose_mode_ == PoseMode::kPositionAndToolAxis;
            const bool unreachable    = factory->arm_solve_->last_ik_result() == IKSolver::SolveResult::Unreachable;
            if (tool_axis_only) {
                // 分离判据下分别报位置与工具轴残余，避免把两项混在一个范数里看不出是哪一项不可达。
                const double position_residual = factory->arm_solve_->last_ik_position_error_norm();
                const double axis_residual_deg = factory->arm_solve_->last_ik_axis_error_norm() / kDegToRad;
                if (unreachable) {
                    RCLCPP_ERROR(
                        factory->node_->get_logger(),
                        "Cartesian trajectory REJECTED before any motion: the target is UNREACHABLE — the nearest "
                        "reachable pose is still %.6f m away in position and %.3f deg away in tool-axis direction "
                        "(position converge %.1e m / pass %.1e m, axis converge %.3g deg / pass %.3g deg). "
                        "Fix the target, not the solver.",
                        position_residual, axis_residual_deg, position_tolerance_, position_pass_m,
                        axis_converge_tolerance_ / kDegToRad, axis_tolerance_ / kDegToRad);
                } else {
                    RCLCPP_ERROR(
                        factory->node_->get_logger(),
                        "Cartesian trajectory REJECTED before any motion: inverse kinematics failed numerically "
                        "(residual %.6f m in position, %.3f deg in tool-axis direction); reachability is unknown.",
                        position_residual, axis_residual_deg);
                }
            } else {
                const char* unit       = position_only ? "m (position only)" : "mixed m+rad (6-D pose)";
                const double tolerance = position_only ? position_tolerance_ : IKSolver::tuning().tolerance;
                if (unreachable) {
                    // 这是「目标不可达」，不是「求解器坏了」：报出最近可达位姿离终点还有多远，
                    // 让操作者知道该改目标，而不是去查逆解器。
                    if (position_only) {
                        RCLCPP_ERROR(
                            factory->node_->get_logger(),
                            "Cartesian trajectory REJECTED before any motion: the target is UNREACHABLE — the nearest "
                            "reachable pose is still %.6f m away from it (position converge %.1e m / pass %.1e m). "
                            "Without this pre-check the arm would have walked to the edge of its workspace and only then "
                            "aborted. Fix the target, not the solver.",
                            residual, tolerance, position_pass_m);
                    } else {
                        RCLCPP_ERROR(
                            factory->node_->get_logger(),
                            "Cartesian trajectory REJECTED before any motion: the target is UNREACHABLE — the nearest reachable "
                            "pose is still %.6f %s away from it (IK tolerance is %.1e %s). Without this pre-check the arm would "
                            "have walked to the edge of its workspace and only then aborted. Fix the target, not the solver.",
                            residual, unit, tolerance, unit);
                    }
                } else {
                    RCLCPP_ERROR(
                        factory->node_->get_logger(),
                        "Cartesian trajectory REJECTED before any motion: inverse kinematics failed numerically "
                        "(residual %.6f %s); reachability is unknown.",
                        residual, unit);
                }
            }
            return false;
        }
        if (relaxed_position) {
            // 预检通过，但终点只是靠位置通过容差成立：收敛判据其实达不到，臂会停在
            // 最近可达位姿。必须打出来，否则「预检没报错」会被误读成「精确到位」。
            RCLCPP_WARN(
                factory->node_->get_logger(),
                "target accepted with the relaxed position pass tolerance: nearest reachable pose is %.4f m away "
                "(converge %.1e m, pass %.1e m); the arm will stop short",
                relaxed_position_m, position_tolerance_, position_pass_m);
        }
        if (pose_mode_ == PoseMode::kPositionAndToolAxis && relaxed_axis) {
            // 预检通过，但终点只是靠放宽的通过容差成立：1° 收敛判据其实达不到。
            // 必须打出来，否则「预检没报错」会被误读成「工具轴精确对齐」。
            RCLCPP_WARN(
                factory->node_->get_logger(),
                "5D target accepted with the relaxed tool-axis tolerance: nearest reachable axis error %.3f deg "
                "(convergence target %.3g deg, pass tolerance %.3g deg); the tool will NOT be exactly aligned",
                relaxed_axis_deg, axis_converge_tolerance_ / kDegToRad, axis_tolerance_ / kDegToRad);
        }
    }

    // 补偿开启时先等第一帧基座样本并建立 world 锚点；锚点与轨迹时钟同一拍建立，
    // 否则首点目标会带一个「装载到锚定」之间的基座位移偏差。
    if (start_pending_) {
        if (!begin_motion(time)) {
            return true;
        }
        start_pending_ = false;
    }

    // world 保持子相：轨迹已走完，继续用同一锚点把末端钉在 world。
    if (state == TrajPhase::HOLD) {
        return run_world_hold(time);
    }

    BaseMotionSample base_sample;
    int64_t base_age_ns = 0;
    if (comp_active_) {
        if (!fetch_base_sample(time, &base_sample, &base_age_ns)) {
            // 断流：冻结轨迹时间轴（不推进），保持上一拍参考；超过阈值由 freeze_command 报故障。
            if (!freeze_command(time)) {
                set_fault_stage("base motion state unavailable (frozen too long)");
                return false;
            }
            return true;
        }
    }

    // 冻结过的时长整体后移轨迹时钟：冻结期间参考停住，恢复后从停住处继续。
    // 本拍先算出「如果本拍成功」应提交的偏移，只有真正跑完才提交（commit_freeze）——
    // IK 失败会与基座样本可用交替出现，若在取到样本时就清冻结，冻结计时每拍归零，
    // 「冻结超过故障阈值切 idel」永远触发不了。
    int64_t effective_offset_ns = freeze_offset_ns_;
    if (frozen_since_ns_ != 0) {
        effective_offset_ns += std::max<int64_t>(0, time.nanoseconds() - frozen_since_ns_);
    }
    const rclcpp::Time traj_time = time - rclcpp::Duration(std::chrono::nanoseconds(effective_offset_ns));
    traj.update(traj_time, point);
    if (point.pos.size() != static_cast<Eigen::Index>(task_dof_) || point.vel.size() != static_cast<Eigen::Index>(task_dof_)
        || point.acc.size() != static_cast<Eigen::Index>(task_dof_) || !point.pos.allFinite() || !point.vel.allFinite()
        || !point.acc.allFinite()) {
        state = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("Cartesian trajectory sampling");
        return false;
    }

    // 补偿后的任务参考：补偿关闭时就是规划点本身。
    const Eigen::VectorXd* target_pose = &point.pos;
    const Eigen::VectorXd* target_vel  = &point.vel;
    const Eigen::VectorXd* target_acc  = &point.acc;
    if (comp_active_) {
        if (!compensator_.compensate(point.pos, point.vel, point.acc, base_sample, &comp_pose_, &comp_vel_, &comp_acc_)) {
            if (!freeze_command(time)) {
                set_fault_stage("base compensation produced a non-finite reference");
                return false;
            }
            return true;
        }
        // 位姿、速度、加速度必须成套替换：inverse_dynamic 会用后两者经 J⁻¹ 映射出
        // 关节速度/加速度再算 RNEA，只补位姿等于让逆动力学前馈算错。
        target_pose = &comp_pose_;
        target_vel  = &comp_vel_;
        target_acc  = &comp_acc_;
    }

    // 逆解初值：补偿开启时用**上一拍解**热启动（与 inertial_hold 一致）。
    // 用实测角作种子在补偿开启时有隐患：基座以 0.15 m/s 行进时参考每拍走 0.3 mm，
    // 而实测角含 PD 跟踪滞后，误差更容易超出 10 次迭代的收敛域，一旦失败就会一直失败。
    if (comp_active_ && ik_seed_valid_ && ik_seed_.size() == static_cast<Eigen::Index>(joint_count_)) {
        joint_pos_ = ik_seed_;
    } else {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
    }

    try {
        if (!factory->arm_solve_->inverse_kinamic(*target_pose, &joint_pos_)
            || joint_pos_.size() != static_cast<Eigen::Index>(joint_count_) || !joint_pos_.allFinite()) {
            if (comp_active_) {
                // 补偿开启时不中止整段轨迹：冻结在最后一个有效 world 参考并计数，
                // 超过阈值时由 freeze_command 转成可恢复故障（切 idel）。
                ++ik_failure_count_;
                RCLCPP_WARN_THROTTLE(
                    factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
                    "cart_traj: 位姿补偿后逆解失败（残余 %.4f m，iters=%d），冻结在上一拍参考（累计 %u 拍）",
                    factory->arm_solve_->last_ik_error_norm(), factory->arm_solve_->last_ik_iterations(), ik_failure_count_);
                if (!freeze_command(time)) {
                    set_fault_stage("Cartesian trajectory inverse kinematics (frozen too long)");
                    return false;
                }
                return true;
            }
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Cartesian trajectory inverse kinematics");
            if (joint_count_ == 6) {
                // 打印「目标」与「当前实测关节角的正解」以及二者的任务空间误差范数，
                // 用于区分「目标不可达」与「迭代不收敛」。
                Eigen::VectorXd seed_joints(6);
                for (std::size_t i = 0; i < 6; ++i) {
                    seed_joints(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
                }
                Eigen::VectorXd measured_task(6);
                double error_norm = -1.0;
                if (factory->arm_solve_->forward_kinamic(seed_joints, &measured_task)) {
                    Eigen::VectorXd task_error(6);
                    if (factory->task_map_->error_map(point.pos, measured_task, &task_error)) {
                        error_norm = task_error.norm();
                    }
                }
                RCLCPP_WARN_THROTTLE(
                    factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
                    "Cartesian IK failed at t=%.3f s: %s, ik_err=%.3e (iters=%d), tracking_err=%.6f\n"
                    "  target (9dp) = [%.9f, %.9f, %.9f, %.9f, %.9f, %.9f]\n"
                    "  seed   (9dp) = [%.9f, %.9f, %.9f, %.9f, %.9f, %.9f]\n"
                    "  fk(seed)     = [%.4f %.4f %.4f | %.4f %.4f %.4f]",
                    (time - traj_start_time_).seconds(),
                    factory->arm_solve_->last_ik_result() == IKSolver::SolveResult::Unreachable
                        ? "target is UNREACHABLE (iteration stalled at the edge of the reachable set)"
                        : "solver failed numerically (reachability unknown)",
                    factory->arm_solve_->last_ik_error_norm(), factory->arm_solve_->last_ik_iterations(), error_norm, point.pos(0),
                    point.pos(1), point.pos(2), point.pos(3), point.pos(4), point.pos(5), seed_joints(0), seed_joints(1), seed_joints(2),
                    seed_joints(3), seed_joints(4), seed_joints(5), measured_task(0), measured_task(1), measured_task(2), measured_task(3),
                    measured_task(4), measured_task(5));
            }
            return false;
        }
        // 收敛成功：把本拍解留作下一拍的逆解种子。
        if (comp_active_) {
            ik_seed_ = joint_pos_;
            ik_seed_valid_ = true;
        }
        // 补偿开启时限位是硬约束：解超限说明物理上已无法继续在 world 里保持该点，
        // 继续追只会把关节顶到硬限位，因此与 IK 失败走同一条冻结退化路径。
        if (comp_active_) {
            const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
            const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
            if (lower.size() == static_cast<Eigen::Index>(joint_count_)
                && upper.size() == static_cast<Eigen::Index>(joint_count_)) {
                for (std::size_t i = 0; i < joint_count_; ++i) {
                    const auto index = static_cast<Eigen::Index>(i);
                    if (joint_pos_(index) < lower(index) - kCartJointLimitSlack
                        || joint_pos_(index) > upper(index) + kCartJointLimitSlack) {
                        ++limit_reject_count_;
                        RCLCPP_WARN_THROTTLE(
                            factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
                            "cart_traj: 补偿后 joint%zu 解出 %.4f rad，超出模型限位 [%.4f, %.4f]，冻结在上一拍参考"
                            "（累计 %u 拍）",
                            i + 1, joint_pos_(index), lower(index), upper(index), limit_reject_count_);
                        if (!freeze_command(time)) {
                            set_fault_stage("compensated solution outside joint limits (frozen too long)");
                            return false;
                        }
                        return true;
                    }
                }
            }
        }
        if (!factory->arm_solve_->inverse_dynamic(joint_pos_, *target_vel, *target_acc, task_force_, &torque_)
            || torque_.size() != static_cast<Eigen::Index>(joint_count_) || !torque_.allFinite()) {
            if (comp_active_) {
                if (!freeze_command(time)) {
                    set_fault_stage("Cartesian trajectory inverse dynamics (frozen too long)");
                    return false;
                }
                return true;
            }
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Cartesian trajectory inverse dynamics");
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "Cartesian trajectory solve failed: %s", error.what());
        if (comp_active_) {
            ++ik_failure_count_;
            if (!freeze_command(time)) {
                set_fault_stage("Cartesian trajectory solve threw (frozen too long)");
                return false;
            }
            return true;
        }
        state = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("Cartesian trajectory solve threw");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(joint_pos_(index));
        command.velocity = 0.0f;
        command.torque   = static_cast<float>(torque_(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
        // 冻结要保持在「本拍刚下发的参考」上，不能是进入状态时的旧值。
        if (comp_active_) {
            hold_position_[i] = command.position;
        }
    }

    cache_status(
        time, true, true, false, static_cast<double>(base_age_ns) / 1e6, true, factory->arm_solve_->last_ik_iterations());
    if (comp_active_) {
        // 本拍全链路成功：提交冻结偏移（若刚经历过冻结）。
        commit_freeze(effective_offset_ns, time);
    }

    if (trajectory_finished(traj, traj_start_time_, traj_time)) {
        // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
        latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
        if (comp_active_) {
            // 轨迹走完但还没到「放下」的时刻：留在 HOLD 相继续把末端钉在 world，
            // 直到 exp_state 改变或新轨迹到达。夹爪闭合/抬升都在这个窗口里。
            hold_pose_ = traj.back().pos;
            traj.stop();
            state = TrajPhase::HOLD;
            RCLCPP_INFO(
                factory->node_->get_logger(), "cart_traj: 轨迹走完，进入 world 保持子相（锚点系终点 %.4f, %.4f, %.4f）",
                hold_pose_(0), hold_pose_(1), hold_pose_(2));
        } else {
            traj.stop();
            state = TrajPhase::STOP;
        }
    }

    return true;
}

bool CartTrajState::fetch_base_sample(const rclcpp::Time& time, BaseMotionSample* extrapolated, int64_t* age_ns) {
    if (extrapolated == nullptr || factory == nullptr || factory->base_motion_ == nullptr) {
        return false;
    }

    BaseMotionSample fresh;
    if (factory->base_motion_->copy_latest(&fresh)) {
        if (fresh.stamp_ns > last_base_.stamp_ns) {
            last_base_ = fresh;
        }
    } else if (!factory->base_motion_->ready()) {
        return false;
    }
    if (last_base_.stamp_ns <= 0) {
        return false;
    }

    const int64_t now_ns = time.nanoseconds();
    const int64_t age    = now_ns - last_base_.stamp_ns;
    if (age_ns != nullptr) {
        *age_ns = age;
    }
    if (age > comp_timeout_ns_ || age < -comp_timeout_ns_) {
        return false;
    }

    *extrapolated = arm_controller::extrapolate_base_motion(last_base_, now_ns, comp_extrapolation_ns_);
    return true;
}

bool CartTrajState::begin_motion(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr) {
        return false;
    }

    comp_vel_.setZero();
    comp_acc_.setZero();

    if (!comp_enabled_) {
        comp_active_      = false;
        freeze_offset_ns_ = 0;
        frozen_since_ns_  = 0;
        traj.start(time);
        traj_start_time_ = time;
        factory->arm_solve_->set_iteration_limit(0);
        return true;
    }

    BaseMotionSample sample;
    int64_t age_ns = 0;
    if (fetch_base_sample(time, &sample, &age_ns) && compensator_.set_anchor(sample)) {
        comp_active_      = true;
        freeze_offset_ns_ = 0;
        frozen_since_ns_  = 0;
        traj.start(time);
        traj_start_time_ = time;
        factory->arm_solve_->set_iteration_limit(ik_iterations_);
        // 逆解种子从实测角起步：热启动之后每拍沿用上一拍解（见 run 里的说明）。
        for (std::size_t i = 0; i < joint_count_; ++i) {
            ik_seed_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
        ik_seed_valid_                 = true;
        const Eigen::Matrix3d rotation = sample.orientation.toRotationMatrix();
        RCLCPP_INFO(
            factory->node_->get_logger(),
            "cart_traj: world 锚点已建立 (%.4f, %.4f, %.4f) m，yaw=%.2f deg；本段轨迹启用位姿补偿", sample.position.x(),
            sample.position.y(), sample.position.z(), std::atan2(rotation(1, 0), rotation(0, 0)) / kDegToRad);
        return true;
    }

    const int64_t waited_ns = start_wait_ns_ > 0 ? time.nanoseconds() - start_wait_ns_ : 0;
    if (start_wait_ns_ > 0 && waited_ns > comp_timeout_ns_) {
        // 底盘未就绪：降级为基座系语义。不拒绝运动、也不把整条序列卡死。
        comp_active_      = false;
        freeze_offset_ns_ = 0;
        frozen_since_ns_  = 0;
        traj.start(time);
        traj_start_time_ = time;
        factory->arm_solve_->set_iteration_limit(0);
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "cart_traj: 等待 %.0f ms 仍未收到基座状态（话题 '%s'），本段轨迹降级为基座系语义（无位姿补偿）",
            static_cast<double>(waited_ns) / 1e6,
            factory->base_motion_ != nullptr ? factory->base_motion_->topic().c_str() : "<unset>");
        return true;
    }

    // 还在等首帧：保持进入时的位姿，轨迹时钟不启动。
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    cache_status(time, false, false, true, 0.0, false, 0);
    return false;
}

void CartTrajState::mark_frozen(const rclcpp::Time& time) {
    const int64_t now_ns = time.nanoseconds();
    if (frozen_since_ns_ == 0) {
        frozen_since_ns_ = now_ns;
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "cart_traj: 基座状态不可用（首帧未到/断流/参考不可解），冻结轨迹并保持上一拍参考");
        return;
    }
    const int64_t frozen_ns = now_ns - frozen_since_ns_;
    if (frozen_ns > comp_freeze_warn_ns_) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
            "cart_traj: 已冻结 %.0f ms（告警阈值 %.0f ms，故障阈值 %.0f ms）；超过故障阈值将切回 idel",
            static_cast<double>(frozen_ns) / 1e6, static_cast<double>(comp_freeze_warn_ns_) / 1e6,
            static_cast<double>(comp_freeze_fault_ns_) / 1e6);
    }
}

void CartTrajState::commit_freeze(int64_t effective_offset_ns, const rclcpp::Time& time) {
    if (frozen_since_ns_ == 0) {
        return;
    }
    const int64_t frozen_ns = std::max<int64_t>(0, time.nanoseconds() - frozen_since_ns_);
    freeze_offset_ns_       = effective_offset_ns;
    frozen_since_ns_        = 0;
    RCLCPP_INFO(
        factory->node_->get_logger(), "cart_traj: 基座/参考恢复，冻结 %.1f ms，轨迹从停住处继续",
        static_cast<double>(frozen_ns) / 1e6);
}

bool CartTrajState::freeze_command(const rclcpp::Time& time) {
    if (factory == nullptr || factory->command_.size() != joint_count_) {
        return false;
    }
    // 冻结 = 保持上一拍下发的关节参考 + 前馈通道归零；不推进轨迹时钟。
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    for (auto& value : factory->base_ff_torque_) {
        value = 0.0f;
    }
    factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);

    mark_frozen(time);
    const int64_t frozen_ns = time.nanoseconds() - frozen_since_ns_;
    cache_status(time, true, false, true, 0.0, false, 0);
    return frozen_ns <= comp_freeze_fault_ns_;
}

bool CartTrajState::run_world_hold(const rclcpp::Time& time) {
    BaseMotionSample base;
    int64_t age_ns = 0;
    if (!fetch_base_sample(time, &base, &age_ns)) {
        if (!freeze_command(time)) {
            set_fault_stage("world hold: base motion state unavailable (frozen too long)");
            return false;
        }
        return true;
    }
    int64_t effective_offset_ns = freeze_offset_ns_;
    if (frozen_since_ns_ != 0) {
        effective_offset_ns += std::max<int64_t>(0, time.nanoseconds() - frozen_since_ns_);
    }

    comp_vel_.setZero();
    comp_acc_.setZero();
    if (!compensator_.compensate(hold_pose_, task_zero_, task_zero_, base, &comp_pose_, &comp_vel_, &comp_acc_)) {
        if (!freeze_command(time)) {
            set_fault_stage("world hold: compensation produced a non-finite reference");
            return false;
        }
        return true;
    }

    if (ik_seed_valid_ && ik_seed_.size() == static_cast<Eigen::Index>(joint_count_)) {
        joint_pos_ = ik_seed_;
    } else {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
        }
    }

    try {
        if (!factory->arm_solve_->inverse_kinamic(comp_pose_, &joint_pos_) || !joint_pos_.allFinite()) {
            ++ik_failure_count_;
            RCLCPP_WARN_THROTTLE(
                factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
                "cart_traj/world-hold: 逆解失败（残余 %.4f m），冻结在上一拍参考（累计 %u 拍）",
                factory->arm_solve_->last_ik_error_norm(), ik_failure_count_);
            if (!freeze_command(time)) {
                set_fault_stage("world hold: inverse kinematics failed (frozen too long)");
                return false;
            }
            return true;
        }
        ik_seed_       = joint_pos_;
        ik_seed_valid_ = true;

        const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
        const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
        if (lower.size() == static_cast<Eigen::Index>(joint_count_)
            && upper.size() == static_cast<Eigen::Index>(joint_count_)) {
            for (std::size_t i = 0; i < joint_count_; ++i) {
                const auto index = static_cast<Eigen::Index>(i);
                if (joint_pos_(index) < lower(index) - kCartJointLimitSlack
                    || joint_pos_(index) > upper(index) + kCartJointLimitSlack) {
                    ++limit_reject_count_;
                    RCLCPP_WARN_THROTTLE(
                        factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
                        "cart_traj/world-hold: joint%zu 解出 %.4f rad，超出模型限位 [%.4f, %.4f]，冻结在上一拍参考"
                        "（累计 %u 拍）",
                        i + 1, joint_pos_(index), lower(index), upper(index), limit_reject_count_);
                    if (!freeze_command(time)) {
                        set_fault_stage("world hold: solution outside joint limits (frozen too long)");
                        return false;
                    }
                    return true;
                }
            }
        }

        if (!factory->arm_solve_->inverse_dynamic(joint_pos_, comp_vel_, comp_acc_, task_force_, &torque_)
            || torque_.size() != static_cast<Eigen::Index>(joint_count_) || !torque_.allFinite()) {
            if (!freeze_command(time)) {
                set_fault_stage("world hold: inverse dynamics failed (frozen too long)");
                return false;
            }
            return true;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "cart_traj/world-hold: solve failed: %s",
            error.what());
        if (!freeze_command(time)) {
            set_fault_stage("world hold: solve threw (frozen too long)");
            return false;
        }
        return true;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index    = static_cast<Eigen::Index>(i);
        auto& command       = factory->command_[i];
        command.position    = static_cast<float>(joint_pos_(index));
        command.velocity    = 0.0f;
        command.torque      = static_cast<float>(torque_(index));
        command.kp          = default_kp_[i];
        command.kd          = default_kd_[i];
        command.ki          = 0.0f;
        hold_position_[i]   = command.position;
    }

    cache_status(time, true, true, false, static_cast<double>(age_ns) / 1e6, true, factory->arm_solve_->last_ik_iterations());
    commit_freeze(effective_offset_ns, time);
    return true;
}

void CartTrajState::cache_status(const rclcpp::Time& time, bool base_state_valid, bool comp_active, bool frozen,
                                 double age_ms, bool ik_converged, int ik_iterations) {
    std::unique_lock<std::mutex> lock(status_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return;
    }

    status_snapshot_.comp_enabled         = comp_enabled_;
    status_snapshot_.comp_active          = comp_active;
    status_snapshot_.base_state_valid     = base_state_valid;
    status_snapshot_.world_hold_active    = (state == TrajPhase::HOLD);
    status_snapshot_.frozen               = frozen;
    const int64_t now_ns                  = time.nanoseconds();
    status_snapshot_.freeze_ms =
        frozen && frozen_since_ns_ != 0 ? static_cast<double>(now_ns - frozen_since_ns_) / 1e6 : 0.0;
    status_snapshot_.age_ms               = age_ms;
    status_snapshot_.ik_converged         = ik_converged;
    status_snapshot_.ik_iterations        = ik_iterations;
    status_snapshot_.ik_failure_count     = ik_failure_count_;
    status_snapshot_.limit_reject_count   = limit_reject_count_;
    status_snapshot_.channel              = static_cast<uint8_t>(factory->base_ff_channel_.load(std::memory_order_relaxed));
    status_snapshot_.linear_accel_norm    = comp_active ? last_base_.linear_acceleration.norm() : 0.0;
    status_snapshot_.angular_accel_norm   = comp_active ? last_base_.angular_acceleration.norm() : 0.0;
    status_snapshot_.anchor               = compensator_.anchor();
    status_snapshot_.stamp_ns             = now_ns;
    status_snapshot_.valid                = true;

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        if (i < static_cast<std::size_t>(status_snapshot_.feedforward.size())) {
            status_snapshot_.feedforward(index) =
                i < factory->base_ff_torque_.size() ? static_cast<double>(factory->base_ff_torque_[i]) : 0.0;
        }
        if (i < static_cast<std::size_t>(status_snapshot_.slow.size())) {
            status_snapshot_.slow(index) =
                i < factory->command_.size() ? static_cast<double>(factory->command_[i].torque) : 0.0;
        }
    }
}

void CartTrajState::publish_status() {
    if (status_pub_ == nullptr || factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    StatusSample snapshot;
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (!status_snapshot_.valid) {
            return;
        }
        snapshot = status_snapshot_;
    }

    status_msg_.header.stamp    = rclcpp::Time(snapshot.stamp_ns);
    status_msg_.header.frame_id = "base_link";
    status_msg_.comp_enabled    = snapshot.comp_enabled;
    status_msg_.comp_active     = snapshot.comp_active;
    status_msg_.base_state_valid = snapshot.base_state_valid;
    status_msg_.world_hold_active = snapshot.world_hold_active;
    status_msg_.world_hold_frozen = snapshot.frozen;
    status_msg_.freeze_ms        = snapshot.freeze_ms;
    status_msg_.base_state_age_ms = snapshot.age_ms;
    status_msg_.ik_converged     = snapshot.ik_converged;
    status_msg_.ik_iterations    = static_cast<uint32_t>(snapshot.ik_iterations > 0 ? snapshot.ik_iterations : 0);
    status_msg_.ik_failure_count = snapshot.ik_failure_count;
    status_msg_.limit_reject_count = snapshot.limit_reject_count;
    status_msg_.base_ff_channel  = snapshot.channel;

    const std::size_t count = joint_count_;
    status_msg_.feedforward_torque.resize(count);
    status_msg_.slow_torque.resize(count);
    status_msg_.saturation_count.resize(count);
    for (std::size_t i = 0; i < count; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        status_msg_.feedforward_torque[i] =
            i < static_cast<std::size_t>(snapshot.feedforward.size()) ? snapshot.feedforward(index) : 0.0;
        status_msg_.slow_torque[i] = i < static_cast<std::size_t>(snapshot.slow.size()) ? snapshot.slow(index) : 0.0;
        status_msg_.saturation_count[i] = i < factory->base_ff_saturation_count_.size()
                                              ? factory->base_ff_saturation_count_[i].load(std::memory_order_relaxed)
                                              : 0;
    }
    status_msg_.base_linear_accel_norm  = snapshot.linear_accel_norm;
    status_msg_.base_angular_accel_norm = snapshot.angular_accel_norm;

    const Eigen::Vector3d translation            = snapshot.anchor.translation();
    const Eigen::Quaterniond orientation(snapshot.anchor.linear());
    status_msg_.anchor_pose.position.x           = translation.x();
    status_msg_.anchor_pose.position.y           = translation.y();
    status_msg_.anchor_pose.position.z           = translation.z();
    status_msg_.anchor_pose.orientation.w        = orientation.w();
    status_msg_.anchor_pose.orientation.x        = orientation.x();
    status_msg_.anchor_pose.orientation.y        = orientation.y();
    status_msg_.anchor_pose.orientation.z        = orientation.z();

    status_pub_->publish(status_msg_);
}

JointTrajState::JointTrajState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , point(model_dof_from_context(ctx))
    , traj(model_dof_from_context(ctx), static_cast<int>(kMaxArmTrajectoryPoints))
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    joint_count_ = model_dof_from_context(ctx);
    torque.resize(static_cast<Eigen::Index>(joint_count_));
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);
    hold_position_.resize(joint_count_);
    gravity_.initialize(factory, joint_count_, name.c_str());

    // 多路点 C3 轨迹：configure 与限位解析只在构造阶段做一次；订阅回调负责规划，
    // run() 只采样，不再分配内存。首节点（当前实测关节角）之外最多 kMaxArmTrajectoryPoints 个。
    waypoint_traj_.configure(static_cast<int>(joint_count_), static_cast<int>(kMaxArmTrajectoryPoints) + 1);
    const Eigen::VectorXd* urdf_velocity = factory->model_ != nullptr ? &factory->model_->upper_joint_vel() : nullptr;
    waypoint_max_vel_                   = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_vel", 1.0, urdf_velocity);
    waypoint_max_acc_                   = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_acc", 2.0, nullptr);
    waypoint_max_jerk_                  = resolve_waypoint_limit(factory, joint_count_, "multi_traj_max_jerk", 10.0, nullptr);
    waypoint_pos_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_vel_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_acc_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_jerk_.setZero(static_cast<Eigen::Index>(joint_count_));
    waypoint_duration_pub_ = factory->node_->create_publisher<std_msgs::msg::Float64>("arm_waypoints_duration", rclcpp::QoS(10));

    joint_trajectory_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::JointTrajCmd>(
        "arm_joint_traj", rclcpp::QoS(10), [this](const robot_msgs::msg::JointTrajCmd& msg) {
            if (state != TrajPhase::STOP || !load_trajectory_from_message(msg.position, msg.seconds, joint_count_, &traj)) {
                return;
            }
            // O19：首点重定基到上一帧命令。发布者的 wp0 是发送时刻的实测，与控制器
            // 手里的命令差一个等待期间的塌陷/下垂，直接用它起步就是段首台阶。
            rebase_first_point_on_last_command(factory, joint_count_, &traj, "joint_traj");
            const auto now = factory->node_->get_clock()->now();
            traj.start(now);
            traj_start_time_ = now;
            state            = TrajPhase::MOVING;
        });

    waypoint_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::WaypointTrajCmd>(
        "arm_joint_waypoints", rclcpp::QoS(10),
        [this](const robot_msgs::msg::WaypointTrajCmd& msg) { on_waypoint_command(msg); });
}

void JointTrajState::on_waypoint_command(const robot_msgs::msg::WaypointTrajCmd& msg) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || state != TrajPhase::STOP) {
        return;
    }

    const auto& logger          = factory->node_->get_logger();
    const auto publish_duration = [this](double seconds) {
        if (!waypoint_duration_pub_) {
            return;
        }
        std_msgs::msg::Float64 message;
        message.data = seconds;
        waypoint_duration_pub_->publish(message);
    };

    if (msg.space != robot_msgs::msg::WaypointTrajCmd::SPACE_JOINT) {
        RCLCPP_ERROR(logger, "arm_joint_waypoints expects space=SPACE_JOINT(0), got %u; ignored", static_cast<unsigned>(msg.space));
        return;
    }

    const std::size_t user_count = msg.waypoints.size();
    if (user_count < 1 || user_count > static_cast<std::size_t>(kMaxArmTrajectoryPoints)) {
        RCLCPP_ERROR(logger, "Joint waypoint trajectory expects 1..%d waypoints, got %zu; ignored", kMaxArmTrajectoryPoints, user_count);
        return;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        const auto& waypoint = msg.waypoints[i];
        if (waypoint.pos.size() != joint_count_) {
            RCLCPP_ERROR(
                logger, "Joint waypoint %zu has %zu values, expected %zu; ignored", i + 1, waypoint.pos.size(), joint_count_);
            return;
        }
        for (const float value : waypoint.pos) {
            if (!std::isfinite(value)) {
                RCLCPP_ERROR(logger, "Joint waypoint %zu contains a non-finite value; ignored", i + 1);
                return;
            }
        }
    }

    // 首节点补「上一帧命令」而不是实测（O19）：实测与命令相差一个等待期间的塌陷，
    // 用它起步会在 t=0 打出一个位置台阶。首点的合法性检查仍然针对实测做。
    const auto dof = static_cast<Eigen::Index>(joint_count_);
    // 起点必须是合法状态：仿真若在控制器激活前跌落/撞限位，实测关节可能已经越界。
    const Eigen::VectorXd& lower = factory->model_->lower_joint_limit();
    const Eigen::VectorXd& upper = factory->model_->upper_joint_limit();
    if (lower.size() == dof && upper.size() == dof) {
        for (Eigen::Index i = 0; i < dof; ++i) {
            const double measured = factory->state_[static_cast<std::size_t>(i)].position;
            if (measured < lower(i) - 1e-6 || measured > upper(i) + 1e-6) {
                waypoint_plan_failed_ = true;
                RCLCPP_ERROR(
                    logger,
                    "Joint waypoint trajectory REJECTED: measured joint%ld = %.6f rad is outside the model limit "
                    "[%.6f, %.6f]; reset the arm before planning",
                    static_cast<long>(i + 1), measured, lower(i), upper(i));
                publish_duration(0.0);
                return;
            }
        }
    }
    std::vector<Eigen::VectorXd> nodes(user_count + 1, Eigen::VectorXd::Zero(dof));
    const bool have_last_command = factory->command_.size() == joint_count_;
    for (Eigen::Index i = 0; i < dof; ++i) {
        const auto index = static_cast<std::size_t>(i);
        nodes[0](i)      = have_last_command ? factory->command_[index].position : factory->state_[index].position;
    }
    for (std::size_t i = 0; i < user_count; ++i) {
        const auto& values = msg.waypoints[i].pos;
        for (Eigen::Index j = 0; j < dof; ++j) {
            nodes[i + 1](j) = values[static_cast<std::size_t>(j)];
        }
    }

    const WaypointTrajectory::Limits limits{waypoint_max_vel_, waypoint_max_acc_, waypoint_max_jerk_};
    std::string error;
    if (!waypoint_traj_.plan(
            nodes, limits, msg.total_duration, factory->model_->lower_joint_limit(), factory->model_->upper_joint_limit(), &error)) {
        waypoint_plan_failed_ = true;
        RCLCPP_ERROR(logger, "Joint waypoint trajectory planning failed: %s", error.c_str());
        publish_duration(0.0);
        return;
    }

    publish_duration(waypoint_traj_.duration());
    traj_start_time_ = factory->node_->get_clock()->now();
    waypoint_active_ = true;
    state            = TrajPhase::MOVING;
}

bool JointTrajState::run_waypoint_motion(const rclcpp::Time& time) {
    const auto dof       = static_cast<Eigen::Index>(joint_count_);
    const double elapsed = (time - traj_start_time_).seconds();
    if (!waypoint_traj_.sample(elapsed, &waypoint_pos_, &waypoint_vel_, &waypoint_acc_, &waypoint_jerk_)
        || waypoint_pos_.size() != dof || waypoint_vel_.size() != dof || waypoint_acc_.size() != dof || !waypoint_pos_.allFinite()
        || !waypoint_vel_.allFinite() || !waypoint_acc_.allFinite()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory sampling");
        return false;
    }

    try {
        if (!factory->model_->inverse_dynamic(waypoint_pos_, waypoint_vel_, waypoint_acc_, &torque) || torque.size() != dof
            || !torque.allFinite()) {
            waypoint_active_ = false;
            state            = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("waypoint trajectory inverse dynamics");
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "waypoint trajectory inverse dynamics failed: %s",
            error.what());
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory inverse dynamics");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(waypoint_pos_(index));
        command.velocity = static_cast<float>(waypoint_vel_(index));
        command.torque   = static_cast<float>(torque(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    if (elapsed >= waypoint_traj_.duration()) {
        waypoint_active_ = false;
        state            = TrajPhase::STOP;
        // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
        latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
    }
    return true;
}

bool JointTrajState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || default_kp_.size() != joint_count_ || default_kd_.size() != joint_count_) {
        return false;
    }

    state = TrajPhase::STOP;
    traj.stop();
    // 多路点轨迹不跨状态保留：清标志后 waypoint_traj_ 不会被采样。
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    // 进入时锁存一次当前位置（理由同 CartTrajState::enter）。
    latch_joint_position(factory, joint_count_, &hold_position_);
    write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
    return true;
}

bool JointTrajState::exit(const std::string& next_state) {
    (void)next_state;
    traj.stop();
    state                 = TrajPhase::STOP;
    waypoint_active_      = false;
    waypoint_plan_failed_ = false;
    return true;
}

const std::string& JointTrajState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty() || factory->exp_state_name == fsm_name_) {
        return fsm_name_;
    }
    // 运动中允许被 idel 打断：exit() 会停掉轨迹，IDELState::enter() 再锁存当前位姿并
    // 保持——这就是「停止」的语义（tasks 的 joint_console stop 依赖它）。
    // 其余目标仍要求轨迹走完（STOP）才切换，避免中途直接跳进另一条轨迹。
    if (state == TrajPhase::STOP || factory->exp_state_name == kIdelStateName) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool JointTrajState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    if (waypoint_plan_failed_) {
        // 规划失败由 update() 统一切回 idel；这里只清标志并报告故障阶段。
        waypoint_plan_failed_ = false;
        state                 = TrajPhase::STOP;
        traj.stop();
        set_fault_stage("waypoint trajectory planning");
        return false;
    }

    if (state == TrajPhase::STOP) {
        write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
        return true;
    } else if (waypoint_active_) {
        return run_waypoint_motion(time);
    } else if (state == TrajPhase::MOVING) {
        traj.update(time, point);
        if (point.pos.size() != static_cast<Eigen::Index>(joint_count_) || point.vel.size() != static_cast<Eigen::Index>(joint_count_)
            || point.acc.size() != static_cast<Eigen::Index>(joint_count_) || !point.pos.allFinite() || !point.vel.allFinite()
            || !point.acc.allFinite()) {
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Joint trajectory sampling");
            return false;
        }

        try {
            if (!factory->model_->inverse_dynamic(point.pos, point.vel, point.acc, &torque)
                || torque.size() != static_cast<Eigen::Index>(joint_count_) || !torque.allFinite()) {
                state = TrajPhase::STOP;
                traj.stop();
                set_fault_stage("Joint trajectory inverse dynamics");
                return false;
            }
        } catch (const std::exception& error) {
            RCLCPP_WARN_THROTTLE(
                factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "Joint trajectory inverse dynamics failed: %s",
                error.what());
            state = TrajPhase::STOP;
            traj.stop();
            set_fault_stage("Joint trajectory inverse dynamics");
            return false;
        }

        for (std::size_t i = 0; i < joint_count_; ++i) {
            const auto index = static_cast<Eigen::Index>(i);
            auto& command    = factory->command_[i];
            command.position = static_cast<float>(point.pos(index));
            command.velocity = static_cast<float>(point.vel(index));
            command.torque   = static_cast<float>(torque(index));
            command.kp       = default_kp_[i];
            command.kd       = default_kd_[i];
            command.ki       = 0.0f;
        }

        if (trajectory_finished(traj, traj_start_time_, time)) {
            traj.stop();
            state = TrajPhase::STOP;
            // O19：锁存本周期刚下发的命令（不是实测），段末参考保持连续。
            latch_command_position(factory, joint_count_, &hold_position_, fsm_name_.c_str());
        }
    }
    return true;
}

ServoState::ServoState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    joint_count_ = model_dof_from_context(ctx);
    task_dof_    = 6;
    joint_pos_.resize(static_cast<Eigen::Index>(joint_count_));
    joint_velocity_.resize(static_cast<Eigen::Index>(joint_count_));
    task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_velocity_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_acceleration_.resize(static_cast<Eigen::Index>(task_dof_));
    task_force_.setZero(static_cast<Eigen::Index>(task_dof_));
    torque_.resize(static_cast<Eigen::Index>(joint_count_));
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);

    servo_ctrl_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::ServoCtrlCmd>(
        "arm_servo", rclcpp::QoS(10), [this](const robot_msgs::msg::ServoCtrlCmd& msg) {
            // Vector.pos 承载该命令分量的数值，vel/acc 为轨迹点导数，伺服为单条控制指令只读取 pos。
            if (msg.velocity.pos.size() != task_dof_) {
                return;
            }
            for (std::size_t i = 0; i < task_dof_; ++i) {
                desired_task_velocity_(static_cast<Eigen::Index>(i)) = msg.velocity.pos[i];
            }
            desired_task_acceleration_.setZero();
            if (msg.acceleration.pos.size() == task_dof_) {
                for (std::size_t i = 0; i < task_dof_; ++i) {
                    desired_task_acceleration_(static_cast<Eigen::Index>(i)) = msg.acceleration.pos[i];
                }
            }
            task_force_.setZero();
            if (msg.force.pos.size() == task_dof_) {
                for (std::size_t i = 0; i < task_dof_; ++i) {
                    task_force_(static_cast<Eigen::Index>(i)) = msg.force.pos[i];
                }
            }
        });
}

bool ServoState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;

    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }
    try {
        if (!factory->arm_solve_->forward_kinamic(joint_pos_, &task_position_)
            || task_position_.size() != static_cast<Eigen::Index>(task_dof_) || !task_position_.allFinite()) {
            return false;
        }
    } catch (const std::exception&) {
        return false;
    }

    desired_task_position_ = task_position_;
    desired_task_velocity_.setZero();
    desired_task_acceleration_.setZero();
    task_force_.setZero();
    last_update_time_ = time;
    return true;
}

bool ServoState::exit(const std::string& next_state) {
    (void)next_state;
    return true;
}

const std::string& ServoState::check_switch() const {
    if (factory != nullptr && !factory->exp_state_name.empty() && factory->exp_state_name != fsm_name_) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool ServoState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    double dt         = (time - last_update_time_).seconds();
    last_update_time_ = time;
    if (!std::isfinite(dt) || dt < 0.0) {
        dt = 0.0;
    }

    desired_task_position_.noalias() += desired_task_velocity_ * dt;
    if (!desired_task_position_.allFinite()) {
        set_fault_stage("Servo target integration");
        return false;
    }

    // 用当前实测关节角作为逆解初值，保证迭代从离目标最近的位形出发。
    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    try {
        if (!factory->arm_solve_->inverse_kinamic(desired_task_position_, &joint_pos_)
            || !factory->arm_solve_->inverse_velocity(joint_pos_, desired_task_velocity_, &joint_velocity_)
            || !factory->arm_solve_->inverse_dynamic(
                joint_pos_, desired_task_velocity_, desired_task_acceleration_, task_force_, &torque_)) {
            set_fault_stage("Servo solve");
            return false;
        }
    } catch (const std::exception&) {
        set_fault_stage("Servo solve");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(joint_pos_(index));
        command.velocity = static_cast<float>(joint_velocity_(index));
        command.torque   = static_cast<float>(torque_(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }
    return true;
}

AdmittanceState::AdmittanceState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx))
    , traj(6, static_cast<int>(kMaxArmTrajectoryPoints))
    , point(6) {
    joint_count_ = model_dof_from_context(ctx);
    task_dof_    = 6;
    joint_pos_.resize(static_cast<Eigen::Index>(joint_count_));
    joint_velocity_.resize(static_cast<Eigen::Index>(joint_count_));
    joint_acceleration_.setZero(static_cast<Eigen::Index>(joint_count_));
    model_torque_.resize(static_cast<Eigen::Index>(joint_count_));
    torque_residual_.resize(static_cast<Eigen::Index>(joint_count_));
    task_force_.setZero(static_cast<Eigen::Index>(task_dof_));
    task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_position_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_velocity_.resize(static_cast<Eigen::Index>(task_dof_));
    desired_task_acceleration_.resize(static_cast<Eigen::Index>(task_dof_));
    position_error_.resize(static_cast<Eigen::Index>(task_dof_));
    velocity_error_.resize(static_cast<Eigen::Index>(task_dof_));
    torque_.resize(static_cast<Eigen::Index>(joint_count_));
    hold_position_.resize(joint_count_);
    gravity_.initialize(factory, joint_count_, name.c_str());
    admittance_mass_.resize(static_cast<Eigen::Index>(task_dof_));
    admittance_damping_.resize(static_cast<Eigen::Index>(task_dof_));
    admittance_stiffness_.resize(static_cast<Eigen::Index>(task_dof_));
    admittance_mass_.setOnes();
    admittance_damping_.setConstant(20.0);
    admittance_stiffness_.setZero();
    load_default_gains(factory, joint_count_, &default_kp_param_, &default_kd_param_, &default_kp_, &default_kd_);

    Eigen::VectorXd default_mass      = Eigen::VectorXd::Ones(static_cast<Eigen::Index>(task_dof_));
    Eigen::VectorXd default_damping   = Eigen::VectorXd::Constant(static_cast<Eigen::Index>(task_dof_), 20.0);
    Eigen::VectorXd default_stiffness = Eigen::VectorXd::Zero(static_cast<Eigen::Index>(task_dof_));
    load_admittance_parameters("admittance_mass", default_mass, admittance_mass_);
    load_admittance_parameters("admittance_damping", default_damping, admittance_damping_);
    load_admittance_parameters("admittance_stiffness", default_stiffness, admittance_stiffness_);

    admittance_cmd_sub_ = factory->node_->create_subscription<robot_msgs::msg::AdmittanceCmd>(
        "arm_admittance", rclcpp::QoS(10), [this](const robot_msgs::msg::AdmittanceCmd& msg) {
            if (trajectory_active_ || !load_trajectory_from_message(msg.position, msg.seconds, task_dof_, &traj)) {
                return;
            }
            const auto now = factory->node_->get_clock()->now();
            traj.start(now);
            traj_start_time_           = now;
            last_update_time_          = now;
            desired_task_position_     = traj.front().pos;
            desired_task_velocity_     = traj.front().vel;
            desired_task_acceleration_ = traj.front().acc;
            trajectory_active_         = true;
        });
}

bool AdmittanceState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;

    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i))      = factory->state_[i].position;
        joint_velocity_(static_cast<Eigen::Index>(i)) = factory->state_[i].velocity;
    }
    try {
        if (!factory->arm_solve_->forward_kinamic(joint_pos_, &task_position_)
            || task_position_.size() != static_cast<Eigen::Index>(task_dof_) || !task_position_.allFinite()) {
            return false;
        }
    } catch (const std::exception&) {
        return false;
    }

    traj.stop();
    trajectory_active_     = false;
    desired_task_position_ = task_position_;
    desired_task_velocity_.setZero();
    desired_task_acceleration_.setZero();
    task_force_.setZero();
    last_update_time_ = time;
    // 轨迹未激活时按锁存值保持；进入时锁存一次当前位置（理由同 CartTrajState::enter）。
    latch_joint_position(factory, joint_count_, &hold_position_);
    return true;
}

bool AdmittanceState::exit(const std::string& next_state) {
    (void)next_state;
    // 必须清理：check_switch() 的切换前提是 !trajectory_active_，若离开时不清零，
    // 再次进入本状态或经由失败路径切换时会被永久挡住。
    traj.stop();
    trajectory_active_ = false;
    return true;
}

const std::string& AdmittanceState::check_switch() const {
    if (factory != nullptr && !trajectory_active_ && !factory->exp_state_name.empty() && factory->exp_state_name != fsm_name_) {
        return factory->exp_state_name;
    }
    return fsm_name_;
}

bool AdmittanceState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->arm_solve_ == nullptr || factory->model_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    if (!trajectory_active_) {
        write_hold_command(factory, joint_count_, hold_position_, default_kp_, default_kd_, &gravity_, fsm_name_.c_str());
        return true;
    }

    traj.update(time, point);
    if (point.pos.size() != static_cast<Eigen::Index>(task_dof_) || point.vel.size() != static_cast<Eigen::Index>(task_dof_)
        || point.acc.size() != static_cast<Eigen::Index>(task_dof_) || !point.pos.allFinite() || !point.vel.allFinite()
        || !point.acc.allFinite()) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance trajectory sampling");
        return false;
    }

    double dt         = (time - last_update_time_).seconds();
    last_update_time_ = time;
    if (!std::isfinite(dt) || dt < 0.0) {
        dt = 0.0;
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index       = static_cast<Eigen::Index>(i);
        joint_pos_(index)      = factory->state_[i].position;
        joint_velocity_(index) = factory->state_[i].velocity;
    }
    joint_acceleration_.setZero();

    try {
        if (!factory->model_->inverse_dynamic(joint_pos_, joint_velocity_, joint_acceleration_, &model_torque_)) {
            traj.stop();
            trajectory_active_ = false;
            set_fault_stage("Admittance inverse dynamics");
            return false;
        }
    } catch (const std::exception&) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance inverse dynamics");
        return false;
    }
    // 外力残差 = 实测力矩 − 模型力矩 − 基座加速度前馈。
    // 第三项是**已知输入**：它由控制器出口叠进 effort，实测力矩里一定含它；不扣掉的话
    // 基座一加速就会被导纳当成外界推力（0.75 m/s² 时约 0.6 N·m/关节，等效 2 N 以上），
    // 手臂会朝基座加速度的反方向「退让」。
    const bool base_ff_applied =
        factory->base_ff_channel_.load(std::memory_order_relaxed)
        == static_cast<int>(FSMArmControlFactory::BaseFfChannel::kMotion);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index          = static_cast<Eigen::Index>(i);
        const double base_ff_term = (base_ff_applied && i < factory->base_ff_torque_.size())
                                        ? static_cast<double>(factory->base_ff_torque_[i])
                                        : 0.0;
        torque_residual_(index) = factory->state_[i].torque - model_torque_(index) - base_ff_term;
    }
    try {
        if (!factory->arm_solve_->static_force(joint_pos_, torque_residual_, &task_force_)) {
            traj.stop();
            trajectory_active_ = false;
            set_fault_stage("Admittance static force mapping");
            return false;
        }
    } catch (const std::exception&) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance static force mapping");
        return false;
    }

    position_error_.noalias() = desired_task_position_ - point.pos;
    velocity_error_.noalias() = desired_task_velocity_ - point.vel;
    desired_task_acceleration_ =
        point.acc
        + (task_force_ - admittance_damping_.cwiseProduct(velocity_error_) - admittance_stiffness_.cwiseProduct(position_error_))
              .cwiseQuotient(admittance_mass_);
    desired_task_velocity_.noalias() += desired_task_acceleration_ * dt;
    desired_task_position_.noalias() += desired_task_velocity_ * dt;
    if (!desired_task_position_.allFinite() || !desired_task_velocity_.allFinite() || !desired_task_acceleration_.allFinite()) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance command integration");
        return false;
    }

    try {
        task_force_.setZero();
        if (!factory->arm_solve_->inverse_kinamic(desired_task_position_, &joint_pos_)
            || !factory->arm_solve_->inverse_velocity(joint_pos_, desired_task_velocity_, &torque_)
            || !factory->arm_solve_->inverse_dynamic(
                joint_pos_, desired_task_velocity_, desired_task_acceleration_, task_force_, &model_torque_)) {
            traj.stop();
            trajectory_active_ = false;
            set_fault_stage("Admittance solve");
            return false;
        }
    } catch (const std::exception&) {
        traj.stop();
        trajectory_active_ = false;
        set_fault_stage("Admittance solve");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        const auto index = static_cast<Eigen::Index>(i);
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(joint_pos_(index));
        command.velocity = static_cast<float>(torque_(index));
        command.torque   = static_cast<float>(model_torque_(index));
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    if (trajectory_finished(traj, traj_start_time_, time)) {
        traj.stop();
        trajectory_active_ = false;
    }
    return true;
}

TeachPendantState::TeachPendantState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    std::vector<std::string> joints;
    factory->node_->get_parameter("joints", joints);
    joint_count_ = joints.size();
    factory->node_->get_parameter("default_kd", default_kd_param_);

    const std::size_t param_capacity = std::max(joint_count_, default_kd_param_.size());
    default_kd_param_.reserve(param_capacity);
    default_kd_.resize(joint_count_);
    joint_pos_.resize(joint_count_);
    task_zero_.setZero(6);
    gravity_torque_.resize(joint_count_);
    end_effector_pose_.resize(6);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        default_kd_[i] = i < default_kd_param_.size() ? static_cast<float>(default_kd_param_[i]) : 0.0f;
    }
}

bool TeachPendantState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || last_state != "idel" || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    return true;
}

bool TeachPendantState::exit(const std::string& next_state) {
    return next_state == "idel";
}

const std::string& TeachPendantState::check_switch() const {
    if (factory != nullptr && factory->exp_state_name == kIdelStateName) {
        return kIdelStateName;
    }
    return fsm_name_;
}

bool TeachPendantState::run(const rclcpp::Time& time) {
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_) {
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        joint_pos_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    try {
        if (!factory->arm_solve_->inverse_dynamic(joint_pos_, task_zero_, task_zero_, task_zero_, &gravity_torque_)
            || !factory->arm_solve_->forward_kinamic(joint_pos_, &end_effector_pose_)) {
            RCLCPP_WARN_THROTTLE(factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "Teach pendant solve failed");
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000, "Teach pendant gravity compensation failed: %s",
            error.what());
        return false;
    }

    if (gravity_torque_.size() != static_cast<Eigen::Index>(joint_count_) || !gravity_torque_.allFinite() || end_effector_pose_.size() != 6
        || !end_effector_pose_.allFinite()) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
            "Teach pendant solve returned invalid result: gravity torque size=%ld, pose size=%ld", gravity_torque_.size(),
            end_effector_pose_.size());
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        auto& command    = factory->command_[i];
        command.position = factory->state_[i].position;
        command.velocity = 0.0f;
        command.torque   = static_cast<float>(gravity_torque_(static_cast<Eigen::Index>(i)));
        command.kp       = 0.0f;
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    RCLCPP_INFO_THROTTLE(
        factory->node_->get_logger(), *factory->node_->get_clock(), 200,
        "Teach pendant end-effector pose: position[x=%.6f, y=%.6f, z=%.6f], "
        "rotation_vector[rx=%.6f, ry=%.6f, rz=%.6f]",
        end_effector_pose_(0), end_effector_pose_(1), end_effector_pose_(2), end_effector_pose_(3), end_effector_pose_(4),
        end_effector_pose_(5));

    return true;
}



ParamterMeasureState::ParamterMeasureState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx))
    , move_to_start_trajectory_(factory->model_->dof(), 4) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    std::vector<std::string> joints;
    factory->node_->get_parameter("joints", joints);
    joint_count_ = joints.size();
    factory->node_->get_parameter("default_kp", default_kp_param_);
    factory->node_->get_parameter("default_kd", default_kd_param_);
    factory->node_->get_parameter("measure_trajectory_period", trajectory_period_);
    factory->node_->get_parameter("measure_trajectory_repeat_cnt", trajectory_repeat_cnt_);
    factory->node_->get_parameter("measure_move_to_start_duration", move_to_start_duration_);
    factory->node_->get_parameter("measure_csv_file_path", measure_csv_file_path_);
    factory->node_->get_parameter("measure_record_sample_rate", measure_record_sample_rate_);
    // O10：激励轨迹的随机种子。0 = 每次按当前时间随机（不可复现），非 0 = 固定可复现。
    int64_t measure_trajectory_seed = 0;
    factory->node_->get_parameter("measure_trajectory_seed", measure_trajectory_seed);
    double end_effector_x_lower_limit;
    double end_effector_x_upper_limit;
    double end_effector_y_lower_limit;
    double end_effector_y_upper_limit;
    double end_effector_z_lower_limit;
    double end_effector_z_upper_limit;
    double traj_torque_limit_rate;
    double end_effector_tool_offset;
    double traj_collision_safe_distance;
    double traj_ground_clearance;
    factory->node_->get_parameter("measure_traj_torque_limit_rate", traj_torque_limit_rate);
    factory->node_->get_parameter("measure_end_effector_tool_offset", end_effector_tool_offset);
    // O12：碰撞限制。0 = 关闭。实际生效值会打进 "激励约束：" 日志行。
    factory->node_->get_parameter("measure_traj_collision_safe_distance", traj_collision_safe_distance);
    factory->node_->get_parameter("measure_traj_ground_clearance", traj_ground_clearance);
    factory->node_->get_parameter("measure_end_effector_x_lower_limit", end_effector_x_lower_limit);
    factory->node_->get_parameter("measure_end_effector_x_upper_limit", end_effector_x_upper_limit);
    factory->node_->get_parameter("measure_end_effector_y_lower_limit", end_effector_y_lower_limit);
    factory->node_->get_parameter("measure_end_effector_y_upper_limit", end_effector_y_upper_limit);
    factory->node_->get_parameter("measure_end_effector_z_lower_limit", end_effector_z_lower_limit);
    factory->node_->get_parameter("measure_end_effector_z_upper_limit", end_effector_z_upper_limit);

    const std::size_t param_capacity = std::max({joint_count_, default_kp_param_.size(), default_kd_param_.size()});
    default_kp_param_.reserve(param_capacity);
    default_kd_param_.reserve(param_capacity);
    hold_position_.resize(joint_count_);
    default_kp_.resize(joint_count_);
    default_kd_.resize(joint_count_);
    target_position_.resize(joint_count_);
    excitation_start_position_.resize(joint_count_);
    excitation_end_position_.resize(joint_count_);
    measured_position_.resize(joint_count_);
    measured_velocity_.resize(joint_count_);
    measured_acceleration_.resize(joint_count_);
    measured_torque_.resize(joint_count_);
    prev_position_.resize(joint_count_);
    prev_velocity_.resize(joint_count_);
    start_point_.pos.resize(joint_count_);
    start_point_.vel.resize(joint_count_);
    start_point_.acc.resize(joint_count_);
    end_point_.pos.resize(joint_count_);
    end_point_.vel.resize(joint_count_);
    end_point_.acc.resize(joint_count_);

    trajectory_period_          = trajectory_period_ > 0.0 ? trajectory_period_ : 10.0;
    trajectory_repeat_cnt_      = trajectory_repeat_cnt_ > 0 ? trajectory_repeat_cnt_ : 1;
    move_to_start_duration_     = move_to_start_duration_ > 0.0 ? move_to_start_duration_ : 3.0;
    measure_record_sample_rate_ = measure_record_sample_rate_ > 0.0 ? measure_record_sample_rate_ : 500.0;
    if (measure_csv_file_path_.empty()) {
        measure_csv_file_path_ = "measured_for_identification.csv";
    }
    for (std::size_t i = 0; i < joint_count_; ++i) {
        default_kp_[i] = i < default_kp_param_.size() ? static_cast<float>(default_kp_param_[i]) : 0.0f;
        default_kd_[i] = i < default_kd_param_.size() ? static_cast<float>(default_kd_param_[i]) : 0.0f;
    }

    const std::string urdf_path = factory->node_->get_parameter("urdf_path").as_string();
    excitation_trajectory_      = std::make_shared<ExcitationTrajectory>(urdf_path);
    excitation_trajectory_->set_seed(static_cast<std::uint64_t>(measure_trajectory_seed));
    excitation_trajectory_->end_effector_x_lower_limit   = end_effector_x_lower_limit;
    excitation_trajectory_->end_effector_x_upper_limit   = end_effector_x_upper_limit;
    excitation_trajectory_->end_effector_y_lower_limit   = end_effector_y_lower_limit;
    excitation_trajectory_->end_effector_y_upper_limit   = end_effector_y_upper_limit;
    excitation_trajectory_->end_effector_z_lower_limit   = end_effector_z_lower_limit;
    excitation_trajectory_->end_effector_z_upper_limit   = end_effector_z_upper_limit;
    excitation_trajectory_->traj_torque_limit_rate       = traj_torque_limit_rate;
    excitation_trajectory_->end_effector_tool_offset     = end_effector_tool_offset;
    excitation_trajectory_->traj_collision_safe_distance = traj_collision_safe_distance;
    excitation_trajectory_->traj_ground_clearance        = traj_ground_clearance;
    paramter_identify_                                   = std::make_unique<ParamterIdentify>(urdf_path);
    const auto record_capacity =
        static_cast<int>(std::ceil(trajectory_period_ * static_cast<double>(trajectory_repeat_cnt_) * measure_record_sample_rate_)) + 2;
    paramter_identify_->application_memory(record_capacity, static_cast<int>(joint_count_));
}

bool ParamterMeasureState::enter(const std::string& last_state, const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || last_state != "idel" || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || excitation_trajectory_ == nullptr || paramter_identify_ == nullptr) {
        return false;
    }

    if (!paramter_identify_->reset_recording()) {
        RCLCPP_WARN(factory->node_->get_logger(), "Previous parameter identification CSV save is still running");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        hold_position_[i] = factory->state_[i].position;
        auto& command     = factory->command_[i];
        command.position  = hold_position_[i];
        command.velocity  = 0.0f;
        command.torque    = 0.0f;
        command.kp        = default_kp_[i];
        command.kd        = default_kd_[i];
        command.ki        = 0.0f;
    }

    measure_done_                 = false;
    trajectory_generation_failed_ = false;
    csv_save_requested_           = false;
    record_full_warned_           = false;
    has_prev_sample_              = false;
    measure_phase_                = MeasurePhase::WaitingForTrajectory;
    phase_start_time_             = time;
    measure_start_time_           = time;
    excitation_trajectory_->generate(trajectory_period_, trajectory_repeat_cnt_);

    return true;
}

bool ParamterMeasureState::exit(const std::string& next_state) {
    return next_state == "idel";
}

const std::string& ParamterMeasureState::check_switch() const {
    if (factory != nullptr && measure_phase_ == MeasurePhase::HoldingEnd && factory->exp_state_name == kIdelStateName) {
        return kIdelStateName;
    }
    return fsm_name_;
}

bool ParamterMeasureState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || excitation_trajectory_ == nullptr || paramter_identify_ == nullptr
        || factory->state_.size() != joint_count_ || factory->command_.size() != joint_count_) {
        return false;
    }

    if (measure_phase_ == MeasurePhase::WaitingForTrajectory) {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            auto& command    = factory->command_[i];
            command.position = hold_position_[i];
            command.velocity = 0.0f;
            command.torque   = 0.0f;
            command.kp       = default_kp_[i];
            command.kd       = default_kd_[i];
            command.ki       = 0.0f;
        }

        if (trajectory_generation_failed_ || excitation_trajectory_->generate_failed()) {
            return false;
        }
        if (!excitation_trajectory_->generate_is_finished()) {
            return true;
        }

        const auto zero_duration    = rclcpp::Duration::from_seconds(0.0);
        const double total_duration = trajectory_period_ * static_cast<double>(trajectory_repeat_cnt_);
        if (!excitation_trajectory_->get_target_position(zero_duration, excitation_start_position_)
            || !excitation_trajectory_->get_target_position(rclcpp::Duration::from_seconds(total_duration), excitation_end_position_)
            || excitation_start_position_.size() != static_cast<Eigen::Index>(joint_count_)
            || excitation_end_position_.size() != static_cast<Eigen::Index>(joint_count_) || !excitation_start_position_.allFinite()
            || !excitation_end_position_.allFinite()) {
            return false;
        }

        start_point_.time = zero_duration;
        end_point_.time   = zero_duration;

        for (std::size_t i = 0; i < joint_count_; ++i) {
            start_point_.pos(static_cast<Eigen::Index>(i)) = hold_position_[i];
        }
        start_point_.vel.setZero();
        start_point_.acc.setZero();

        end_point_.pos = excitation_start_position_;
        end_point_.vel.setZero();
        end_point_.acc.setZero();

        move_to_start_trajectory_.add_point(start_point_, zero_duration);
        move_to_start_trajectory_.add_point(end_point_, rclcpp::Duration::from_seconds(move_to_start_duration_));
        move_to_start_trajectory_.start(time);
        phase_start_time_ = time;
        // O10：把实际生效的种子与可行性诊断一并打出来——种子用于复现，
        // violation 必须为 0（不为 0 时 generate_failed() 已置位，run() 会直接失败）。
        RCLCPP_INFO(
            factory->node_->get_logger(),
            "激励轨迹就绪：可辨识参数 %d 个，seed=%lu，原始违例 %.3e rad，缩放 %.4f，最终违例 %.3e rad，得分 %.4f",
            excitation_trajectory_->get_available_param_num(), static_cast<unsigned long>(excitation_trajectory_->get_seed()),
            excitation_trajectory_->get_raw_violation(), excitation_trajectory_->get_applied_scale(),
            excitation_trajectory_->get_final_violation(), excitation_trajectory_->get_final_score());
        // 约束的实际生效值也必须打出来（C6：写错的参数名不会有任何提示）。
        // O12：碰撞约束的实际生效值与违例量也在这里打出来——判断「碰撞约束到底有没有在
        // 约束优化」只能看这一行，不能只看 YAML（C6 的教训）。
        RCLCPP_INFO(
            factory->node_->get_logger(),
            "激励约束：关节软限位 %.3f，力矩上限 %.3f×额定，末端工具偏移 %.4f m，末端 z 下限 %.4f m，"
            "连杆间安全间距 %.4f m，地面净空 %.4f m，碰撞违例 %.3e",
            excitation_trajectory_->traj_pos_soft_limit_rate, excitation_trajectory_->traj_torque_limit_rate,
            excitation_trajectory_->end_effector_tool_offset, excitation_trajectory_->end_effector_z_lower_limit,
            excitation_trajectory_->traj_collision_safe_distance, excitation_trajectory_->traj_ground_clearance,
            excitation_trajectory_->get_collision_violation());
        measure_phase_ = MeasurePhase::MovingToStart;
    }

    if (measure_phase_ == MeasurePhase::MovingToStart) {
        move_to_start_trajectory_.update(time, move_to_start_point_);
        if (move_to_start_point_.pos.size() != static_cast<Eigen::Index>(joint_count_) || !move_to_start_point_.pos.allFinite()) {
            return false;
        }

        const bool has_velocity =
            move_to_start_point_.vel.size() == static_cast<Eigen::Index>(joint_count_) && move_to_start_point_.vel.allFinite();
        for (std::size_t i = 0; i < joint_count_; ++i) {
            auto& command    = factory->command_[i];
            command.position = static_cast<float>(move_to_start_point_.pos(static_cast<Eigen::Index>(i)));
            command.velocity = has_velocity ? static_cast<float>(move_to_start_point_.vel(static_cast<Eigen::Index>(i))) : 0.0f;
            command.torque   = 0.0f;
            command.kp       = default_kp_[i];
            command.kd       = default_kd_[i];
            command.ki       = 0.0f;
        }

        if ((time - phase_start_time_).seconds() < move_to_start_duration_) {
            return true;
        }

        measure_start_time_ = time;
        measure_phase_      = MeasurePhase::ExecutingTrajectory;
        return true;
    }

    if (measure_phase_ == MeasurePhase::ExecutingTrajectory) {
        const rclcpp::Duration elapsed = time - measure_start_time_;
        const double total_duration    = trajectory_period_ * static_cast<double>(trajectory_repeat_cnt_);
        const bool trajectory_finished = elapsed.seconds() >= total_duration;
        if (trajectory_finished) {
            target_position_ = excitation_end_position_;
        } else if (
            !excitation_trajectory_->get_target_position(elapsed, target_position_)
            || target_position_.size() != static_cast<Eigen::Index>(joint_count_) || !target_position_.allFinite()) {
            return false;
        }

        const bool has_acceleration = factory->state_acceleration_.size() == joint_count_;
        for (std::size_t i = 0; i < joint_count_; ++i) {
            const auto index          = static_cast<Eigen::Index>(i);
            measured_position_(index) = factory->state_[i].position;
            measured_velocity_(index) = factory->state_[i].velocity;
            measured_torque_(index)   = factory->state_[i].torque;
            // 真实加速度（O8）：MuJoCo 的 qacc。取不到就记 0，报告里会体现出来。
            measured_acceleration_(index) = has_acceleration ? factory->state_acceleration_[i] : 0.0;
        }
        // O8 的最后一环：**时间对齐**。
        //
        // MuJoCo 的 mj_step 是「先 mj_forward 算出 qacc，再积分」：步进结束后
        // mj_data 里的 qacc 是在**步进之前**的状态上算出来的
        //     qacc_k = f(q_{k-1}, v_{k-1}, tau_k)
        // 而 qpos/qvel 已经是步进**之后**的 S_k。两者差一拍，直接配对会让刚体方程
        // M(q)q̈ + h(q,q̇) = τ 对不上——实测模型残差 0.25%（平缓轨迹）。
        // 把位置/速度**延后一拍**再与加速度/力矩配对后，残差降到 **0.0003%**（机器精度）。
        // 时间列同样用上一拍的时间，保持三元组自洽。
        if (has_prev_sample_) {
            const std::size_t remaining =
                paramter_identify_->record_value(prev_position_, prev_velocity_, measured_acceleration_, measured_torque_, prev_time_);
            if (remaining == 0 && !record_full_warned_) {
                // 缓冲区写满：后续样本会被静默丢弃，这里只告警一次，避免实时线程刷屏。
                record_full_warned_ = true;
                RCLCPP_WARN(
                    factory->node_->get_logger(), "measure 记录缓冲区已满（%zu 个样本），后续样本被丢弃；请调大 measure_record_sample_rate",
                    paramter_identify_->record_capacity());
            }
        }
        prev_position_   = measured_position_;
        prev_velocity_   = measured_velocity_;
        prev_time_       = time.seconds();
        has_prev_sample_ = true;

        if (trajectory_finished) {
            measure_done_  = true;
            measure_phase_ = MeasurePhase::HoldingEnd;
            if (!csv_save_requested_) {
                csv_save_requested_ = paramter_identify_->save_csv(measure_csv_file_path_);
            }
        }
    } else if (measure_phase_ == MeasurePhase::HoldingEnd) {
        target_position_ = excitation_end_position_;
    }

    if (target_position_.size() != static_cast<Eigen::Index>(joint_count_) || !target_position_.allFinite()) {
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        auto& command    = factory->command_[i];
        command.position = static_cast<float>(target_position_(static_cast<Eigen::Index>(i)));
        command.velocity = 0.0f;
        command.torque   = 0.0f;
        command.kp       = default_kp_[i];
        command.kd       = default_kd_[i];
        command.ki       = 0.0f;
    }

    return true;
}

// ---------------------------------------------------------------------------
// InertialHoldState：基座运动补偿 / 末端惯性空间保持
// ---------------------------------------------------------------------------

namespace {

/**
 * @brief 把 Isometry 位姿转成 6 维任务坐标（位置 + 旋转向量）
 *
 * 与 @ref Default6DofTaskSpaceMapping::position_map 的约定保持一致：旋转向量取
 * @c AngleAxisd 的 @c angle·axis，小角度时直接置零，避免除零。
 */
bool isometry_to_task_position(const Eigen::Isometry3d& pose, Eigen::VectorXd* task_position) {
    if (task_position == nullptr || task_position->size() != 6 || !pose.matrix().allFinite()) {
        return false;
    }
    task_position->head<3>() = pose.translation();
    const Eigen::AngleAxisd rotation(pose.linear());
    if (std::abs(rotation.angle()) < 1e-12) {
        task_position->tail<3>().setZero();
    } else {
        task_position->tail<3>() = rotation.angle() * rotation.axis();
    }
    return task_position->allFinite();
}

/// 由基座位姿构造 T_world_base（位姿无效时返回单位阵）
Eigen::Isometry3d world_base_transform(const Eigen::Vector3d& position, const Eigen::Quaterniond& orientation) {
    Eigen::Isometry3d transform = Eigen::Isometry3d::Identity();
    const Eigen::Quaterniond normalized = orientation.normalized();
    if (position.allFinite() && normalized.coeffs().allFinite() && normalized.norm() > 1e-9) {
        transform.linear()     = normalized.toRotationMatrix();
        transform.translation() = position;
    }
    return transform;
}

} // namespace

InertialHoldState::InertialHoldState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    auto node = factory->node_;
    std::vector<std::string> joints;
    node->get_parameter("joints", joints);
    joint_count_ = joints.size();
    node->get_parameter("real_mode", real_mode_);

    // 增益：inertial_hold_kp/kd 为空时逐项回落 default_kp/kd（见 ADR：不改全局增益，
    // 否则 reset/重力静差等已验证行为要重做一遍）。
    std::vector<double> default_kp;
    std::vector<double> default_kd;
    node->get_parameter("default_kp", default_kp);
    node->get_parameter("default_kd", default_kd);
    node->get_parameter("inertial_hold_kp", kp_param_);
    node->get_parameter("inertial_hold_kd", kd_param_);

    kp_.resize(joint_count_);
    kd_.resize(joint_count_);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        const float fallback_kp    = i < default_kp.size() ? static_cast<float>(default_kp[i]) : 0.0f;
        const float fallback_kd    = i < default_kd.size() ? static_cast<float>(default_kd[i]) : 0.0f;
        kp_[i]                     = i < kp_param_.size() ? static_cast<float>(kp_param_[i]) : fallback_kp;
        kd_[i]                     = i < kd_param_.size() ? static_cast<float>(kd_param_[i]) : fallback_kd;
    }

    // 基座状态接口与时序参数（构造期读一次；改 YAML 必须重启控制器）。
    double timeout_seconds       = 0.1;
    double max_extrapolation     = 0.05;
    node->get_parameter("base_motion_topic", base_topic_);
    node->get_parameter("base_state_timeout", timeout_seconds);
    node->get_parameter("inertial_hold_max_extrapolation", max_extrapolation);
    node->get_parameter("inertial_hold_ik_iterations", ik_iterations_);
    node->get_parameter("inertial_hold_velocity_ff", velocity_ff_scale_);
    timeout_ns_           = static_cast<int64_t>(std::llround(std::max(0.0, timeout_seconds) * 1e9));
    max_extrapolation_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, max_extrapolation) * 1e9));
    if (ik_iterations_ <= 0) {
        ik_iterations_ = 10;
    }

    // 实时路径的 buffer 全部在构造期分配。
    measured_.setZero(joint_count_);
    seed_.setZero(joint_count_);
    joint_vel_cmd_.setZero(joint_count_);
    zero_.setZero(joint_count_);
    task_target_.setZero(6);
    task_velocity_.setZero(6);
    hold_position_.assign(joint_count_, 0.0f);

    gravity_.initialize(factory, joint_count_, name.c_str());

    // 基座状态由工厂层 BaseMotionProvider 统一订阅，本状态不再自己建订阅。

    // 诊断话题按 200 Hz 发布（控制周期 500 Hz 的 5 倍降采样），避免在实时线程做 ROS 通信。
    status_pub_ = node->create_publisher<robot_msgs::msg::InertialHoldStatus>("~/inertial_hold_status", rclcpp::QoS(10));
    status_timer_ = node->create_wall_timer(std::chrono::milliseconds(5), [this]() { publish_status(); });

    std::string kp_text;
    std::string kd_text;
    for (std::size_t i = 0; i < kp_.size(); ++i) {
        kp_text += (i == 0 ? "" : ", ") + std::to_string(kp_[i]);
        kd_text += (i == 0 ? "" : ", ") + std::to_string(kd_[i]);
    }
    RCLCPP_INFO(
        node->get_logger(),
        "inertial_hold: base topic '%s', timeout %.0f ms, extrapolation limit %.0f ms, IK iteration limit %d, "
        "kp=[%s], kd=[%s]",
        base_topic_.c_str(), static_cast<double>(timeout_ns_) / 1e6, static_cast<double>(max_extrapolation_ns_) / 1e6,
        ik_iterations_, kp_text.c_str(), kd_text.c_str());
}

bool InertialHoldState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr) {
        return false;
    }
    if (real_mode_) {
        // 实机没有基座状态话题，进入只会靠「超时 -> 冻结」拦住，日志里会像运行期故障；
        // 这里按配置错误直接拒绝（与 teach_pendant / measure 的处理一致）。
        RCLCPP_ERROR(factory->node_->get_logger(), "inertial_hold 在 real_mode 下不可用：实机没有基座状态话题");
        return false;
    }
    if (factory->model_ == nullptr || factory->arm_solve_ == nullptr || factory->state_.size() != joint_count_
        || factory->command_.size() != joint_count_ || kp_.size() != joint_count_) {
        RCLCPP_ERROR(factory->node_->get_logger(), "inertial_hold: 模型/求解器/关节缓存未就绪，拒绝进入");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        measured_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }
    if (!measured_.allFinite()) {
        RCLCPP_ERROR(factory->node_->get_logger(), "inertial_hold: 实测关节角含非有限值，拒绝进入");
        return false;
    }

    // 目标快照：world 系 = T_world_base × 当前末端位姿。没有基座状态时退化为单位基座位姿
    // （等于「按 base 系保持」），并明确告警——这不是正常路径。
    Eigen::Isometry3d world_base = Eigen::Isometry3d::Identity();
    BaseSample sample;
    if (read_latest_base_sample(&sample) && sample.stamp_ns > 0) {
        world_base = world_base_transform(sample.position, sample.orientation);
    } else {
        RCLCPP_WARN(
            factory->node_->get_logger(),
            "inertial_hold: 进入时尚未收到基座状态（话题 '%s'），目标暂以单位基座位姿快照；"
            "收到后目标不会重算，请在基座插件已发布后再切入",
            base_topic_.c_str());
    }

    world_target_ = world_base * factory->model_->forward_kinematics(measured_);
    if (!world_target_.matrix().allFinite()) {
        RCLCPP_ERROR(factory->node_->get_logger(), "inertial_hold: 末端位姿正解含非有限值，拒绝进入");
        return false;
    }

    // 参考连续性：第一拍就是当前实测关节角，速度前馈从零开始。
    seed_ = measured_;
    joint_vel_cmd_.setZero();
    for (std::size_t i = 0; i < joint_count_; ++i) {
        hold_position_[i] = static_cast<float>(measured_(static_cast<Eigen::Index>(i)));
    }

    // 逆解按「热启动 + 紧迭代预算」配置；离开时在 exit() 里恢复默认 200 次。
    factory->arm_solve_->set_iteration_limit(ik_iterations_);
    factory->arm_solve_->set_solve_options(0.0, 0.0, 0.0);
    factory->arm_solve_->clear_posture_reference();

    write_command(true);

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_snapshot_                    = StatusSample{};
        status_snapshot_.target             = world_target_;
        status_snapshot_.actual             = world_target_;
        status_snapshot_.base_state_valid   = true;
        status_snapshot_.ik_converged       = true;
        status_snapshot_.valid              = true;
    }

    RCLCPP_INFO(
        factory->node_->get_logger(),
        "inertial_hold: 目标已锁存 world=(%.3f, %.3f, %.3f) m，进入时基座=(%.3f, %.3f) m / yaw=%.2f deg",
        world_target_.translation().x(), world_target_.translation().y(), world_target_.translation().z(),
        world_base.translation().x(), world_base.translation().y(),
        std::atan2(world_base.linear()(1, 0), world_base.linear()(0, 0)) / kDegToRad);
    return true;
}

bool InertialHoldState::exit(const std::string& next_state) {
    (void)next_state;
    if (factory != nullptr && factory->arm_solve_ != nullptr) {
        // 迭代上限是求解器实例状态：不恢复会把 cart_traj 的预检/执行也压到 10 次。
        factory->arm_solve_->set_iteration_limit(0);
    }
    return true;
}

const std::string& InertialHoldState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty() || factory->exp_state_name == fsm_name_) {
        return fsm_name_;
    }
    // 与 idel 一致：任何 exp_state 都可以随时切走（安全出口只有一个方向）。
    return factory->exp_state_name;
}

bool InertialHoldState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr || factory->arm_solve_ == nullptr
        || factory->state_.size() != joint_count_ || factory->command_.size() != joint_count_) {
        return false;
    }

    const int64_t now_ns = time.nanoseconds();

    BaseSample sample;
    if (!read_latest_base_sample(&sample) || sample.stamp_ns <= 0) {
        write_command(true);
        cache_status(world_target_, world_target_, 0.0, 0.0, false, false, now_ns);
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
            "inertial_hold: 尚未收到基座状态（话题 '%s'），指令冻结", base_topic_.c_str());
        return true;
    }

    const int64_t age_ns = now_ns - sample.stamp_ns;
    if (age_ns > timeout_ns_ || age_ns < -timeout_ns_) {
        // 失去世界系参照：只有冻结不会产生突跳。不切状态——切回 idel 会引入一次
        // 状态切换与力矩斜率，而继续外推会让误差无声发散。
        write_command(true);
        cache_status(world_target_, world_target_, 0.0, 0.0, false, false, now_ns);
        RCLCPP_ERROR_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
            "inertial_hold: 基座状态已 %.1f ms 未更新（超时 %.0f ms），关节指令冻结并等待话题恢复",
            static_cast<double>(age_ns) / 1e6, static_cast<double>(timeout_ns_) / 1e6);
        return true;
    }

    const BaseSample state = arm_controller::extrapolate_base_motion(sample, now_ns, max_extrapolation_ns_);
    const Eigen::Isometry3d world_base = world_base_transform(state.position, state.orientation);

    // world 目标 → base 系目标（固定基座模型：base 系就是 Pinocchio 模型的「world」）。
    const Eigen::Isometry3d base_target = world_base.inverse() * world_target_;
    if (!isometry_to_task_position(base_target, &task_target_)) {
        write_command(true);
        cache_status(world_target_, world_target_, 0.0, 0.0, true, false, now_ns);
        RCLCPP_ERROR_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
            "inertial_hold: base 系目标位姿含非有限值，指令冻结");
        return true;
    }

    // 逆解：种子是上一拍解。基座动得慢，相邻两拍目标只差毫米级，热启动通常 1~3 次收敛。
    const bool ik_ok = factory->arm_solve_->inverse_kinamic(task_target_, &seed_);
    if (!ik_ok) {
        // 沿用上一拍指令：目标已不可达时，宁可停在原地等人看，也不把怪解发出去。
        write_command(true);
        cache_status(world_target_, world_target_, 0.0, 0.0, true, false, now_ns);
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
            "inertial_hold: 逆解未收敛（目标可能已超出可达集，残余 %.4f m），沿用上一拍指令；"
            "检查基座轨迹幅值或起始位形",
            factory->arm_solve_->last_ik_position_error_norm());
        return true;
    }

    // 速度前馈：world 系目标固定时，它在 base 系里的速度 = -(Rᵀ·v_base + ω_base × p_base)。
    const Eigen::Matrix3d rotation_base_to_world = world_base.linear();
    const Eigen::Vector3d p_base                 = base_target.translation();
    const Eigen::Vector3d omega_base             = rotation_base_to_world.transpose() * state.angular_velocity;
    const Eigen::Vector3d v_base                 = rotation_base_to_world.transpose() * state.linear_velocity;
    task_velocity_.head<3>()                     = -v_base - omega_base.cross(p_base);
    task_velocity_.tail<3>()                     = -omega_base;
    // 0 = 关闭前馈：关掉后若误差显著变小，说明前馈符号/幅值有问题，而不是刚度不够。
    task_velocity_ *= velocity_ff_scale_;
    if (!factory->arm_solve_->inverse_velocity(seed_, task_velocity_, &joint_vel_cmd_)) {
        joint_vel_cmd_.setZero();
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
            "inertial_hold: 速度前馈求解失败，本周期速度前馈置零");
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        hold_position_[i] = static_cast<float>(seed_(static_cast<Eigen::Index>(i)));
        measured_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }
    write_command(false);

    // 误差用**实测**关节角算（不用解算结果），否则量到的只是自己的参考。
    const Eigen::Isometry3d actual = world_base * factory->model_->forward_kinematics(measured_);
    const double position_error    = (actual.translation() - world_target_.translation()).norm();
    const double orientation_error = Eigen::AngleAxisd(world_target_.linear() * actual.linear().transpose()).angle();
    cache_status(world_target_, actual, position_error, orientation_error, true, true, now_ns);

    return true;
}

bool InertialHoldState::read_latest_base_sample(BaseSample* sample) {
    if (sample == nullptr || factory == nullptr || factory->base_motion_ == nullptr) {
        return false;
    }
    // 实时线程只 try_lock：拿不到锁就沿用上一次成功读到的拷贝（时间戳会自然老化，
    // 若真的断流，超时分支会接管）。
    BaseSample fresh;
    if (factory->base_motion_->copy_latest(&fresh)) {
        if (fresh.stamp_ns > last_base_.stamp_ns) {
            last_base_ = fresh;
        }
    } else if (!factory->base_motion_->ready()) {
        return false;
    }
    *sample = last_base_;
    return sample->stamp_ns > 0;
}

void InertialHoldState::write_command(bool frozen) {
    if (factory == nullptr || factory->command_.size() != joint_count_ || hold_position_.size() != joint_count_
        || kp_.size() != joint_count_ || kd_.size() != joint_count_) {
        return;
    }

    const bool gravity_ok = gravity_.refresh(factory, joint_count_, fsm_name_.c_str());
    for (std::size_t i = 0; i < joint_count_; ++i) {
        auto& command    = factory->command_[i];
        command.position = hold_position_[i];
        // 冻结时速度前馈必须置零：留着上一拍的 v_ref 会让 kd·(v_ref − v) 继续推着臂走。
        command.velocity = frozen ? 0.0f : static_cast<float>(joint_vel_cmd_(static_cast<Eigen::Index>(i)));
        command.torque   = gravity_ok ? gravity_.torque(i) : 0.0f;
        command.kp       = kp_[i];
        command.kd       = kd_[i];
        command.ki       = 0.0f;
    }
}

void InertialHoldState::cache_status(
    const Eigen::Isometry3d& target, const Eigen::Isometry3d& actual, double position_error, double orientation_error,
    bool base_state_valid, bool ik_converged, int64_t stamp_ns) {
    std::unique_lock<std::mutex> lock(status_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return;
    }
    status_snapshot_.target            = target;
    status_snapshot_.actual            = actual;
    status_snapshot_.position_error    = position_error;
    status_snapshot_.orientation_error = orientation_error;
    status_snapshot_.base_state_valid  = base_state_valid;
    status_snapshot_.ik_converged      = ik_converged;
    status_snapshot_.stamp_ns          = stamp_ns;
    status_snapshot_.valid             = true;
}

void InertialHoldState::publish_status() {
    if (status_pub_ == nullptr || factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    StatusSample snapshot;
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (!status_snapshot_.valid) {
            return;
        }
        snapshot = status_snapshot_;
    }

    const auto fill_pose = [](geometry_msgs::msg::Pose* pose, const Eigen::Isometry3d& transform) {
        pose->position.x = transform.translation().x();
        pose->position.y = transform.translation().y();
        pose->position.z = transform.translation().z();
        const Eigen::Quaterniond orientation(transform.linear());
        pose->orientation.w = orientation.w();
        pose->orientation.x = orientation.x();
        pose->orientation.y = orientation.y();
        pose->orientation.z = orientation.z();
    };

    status_msg_.header.stamp    = rclcpp::Time(snapshot.stamp_ns);
    status_msg_.header.frame_id = "world";
    fill_pose(&status_msg_.target_pose, snapshot.target);
    fill_pose(&status_msg_.actual_pose, snapshot.actual);
    status_msg_.position_error    = snapshot.position_error;
    status_msg_.orientation_error = snapshot.orientation_error;
    status_msg_.base_state_valid  = snapshot.base_state_valid;
    status_msg_.ik_converged      = snapshot.ik_converged;
    status_pub_->publish(status_msg_);
}

// =======================================================================================
// base_ff_hold：基座运动前馈保持
// =======================================================================================

BaseFfHoldState::BaseFfHoldState(const std::string& name, std::any ctx)
    : FSM(name, ctx)
    , factory(std::any_cast<FSMArmControlFactory*>(ctx)) {
    if (factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    auto node = factory->node_;
    std::vector<std::string> joints;
    node->get_parameter("joints", joints);
    joint_count_ = joints.size();
    node->get_parameter("real_mode", real_mode_);

    // 保持增益沿用 default_kp/kd：本状态只需要把电机侧稳住，不需要 inertial_hold 那种
    // 高刚度去追世界系目标；多一套 kp/kd 只会多一个未经验证的调参面。
    std::vector<double> default_kp;
    std::vector<double> default_kd;
    node->get_parameter("default_kp", default_kp);
    node->get_parameter("default_kd", default_kd);
    kp_.resize(joint_count_);
    kd_.resize(joint_count_);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        kp_[i] = i < default_kp.size() ? static_cast<float>(default_kp[i]) : 0.0f;
        kd_[i] = i < default_kd.size() ? static_cast<float>(default_kd[i]) : 0.0f;
    }

    node->get_parameter("base_motion_topic", base_topic_);
    double timeout_seconds = 0.1;
    double max_extrapolation = 0.05;
    node->get_parameter("base_state_timeout", timeout_seconds);
    node->get_parameter("inertial_hold_max_extrapolation", max_extrapolation);
    timeout_ns_           = static_cast<int64_t>(std::llround(std::max(0.0, timeout_seconds) * 1e9));
    max_extrapolation_ns_ = static_cast<int64_t>(std::llround(std::max(0.0, max_extrapolation) * 1e9));

    node->get_parameter("base_ff_gain", gain_);
    node->get_parameter("base_ff_max_resonance_hz", max_resonance_hz_);
    std::vector<int64_t> mask_indices;
    node->get_parameter("base_ff_joint_mask", mask_indices);

    mask_.assign(joint_count_, 0);
    for (const int64_t index : mask_indices) {
        if (index >= 1 && index <= static_cast<int64_t>(joint_count_)) {
            mask_[static_cast<std::size_t>(index - 1)] = 1;
        } else {
            RCLCPP_WARN(
                node->get_logger(), "base_ff_hold: base_ff_joint_mask 含越界关节 %ld（有效范围 1..%zu），已忽略",
                static_cast<long>(index), joint_count_);
        }
    }

    measured_.setZero(joint_count_);
    zero_.setZero(joint_count_);
    base_ff_torque_.setZero(joint_count_);
    gravity_torque_.setZero(joint_count_);
    hold_position_.assign(joint_count_, 0.0f);

    status_snapshot_.feedforward.setZero(joint_count_);
    status_snapshot_.gravity.setZero(joint_count_);
    status_msg_.feedforward_torque.assign(joint_count_, 0.0);
    status_msg_.gravity_torque.assign(joint_count_, 0.0);
    status_msg_.saturation_count.assign(joint_count_, 0);

    gravity_.initialize(factory, joint_count_, name.c_str());

    // 基座状态由工厂层 BaseMotionProvider 统一订阅，本状态不再自己建订阅。
    status_pub_ = node->create_publisher<robot_msgs::msg::BaseFfHoldStatus>("~/base_ff_hold_status", rclcpp::QoS(10));
    status_timer_ = node->create_wall_timer(std::chrono::milliseconds(5), [this]() { publish_status(); });

    std::string mask_text;
    for (std::size_t i = 0; i < joint_count_; ++i) {
        mask_text += (i == 0 ? "" : ",") + std::string(mask_[i] ? "1" : "0");
    }
    RCLCPP_INFO(
        node->get_logger(),
        "base_ff_hold: base topic '%s', timeout %.0f ms, extrapolation limit %.0f ms, gain %.3f, mask=[%s], "
        "max resonance %.1f Hz",
        base_topic_.c_str(), static_cast<double>(timeout_ns_) / 1e6,
        static_cast<double>(max_extrapolation_ns_) / 1e6, gain_, mask_text.c_str(), max_resonance_hz_);
}

bool BaseFfHoldState::enter(const std::string& last_state, const rclcpp::Time& time) {
    (void)last_state;
    (void)time;

    if (factory == nullptr || factory->node_ == nullptr) {
        return false;
    }
    if (real_mode_) {
        RCLCPP_ERROR(factory->node_->get_logger(), "base_ff_hold 在 real_mode 下不可用：实机没有基座状态源");
        return false;
    }
    if (factory->model_ == nullptr || factory->state_.size() != joint_count_ || factory->command_.size() != joint_count_
        || factory->base_ff_torque_.size() != joint_count_ || kp_.size() != joint_count_) {
        RCLCPP_ERROR(factory->node_->get_logger(), "base_ff_hold: 模型/关节缓存/前馈通道未就绪，拒绝进入");
        return false;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        measured_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }
    if (!measured_.allFinite()) {
        RCLCPP_ERROR(factory->node_->get_logger(), "base_ff_hold: 实测关节角含非有限值，拒绝进入");
        return false;
    }

    // 目标就是进入时刻的实测关节角（相对车体），不做 world 系目标、不做 IK。
    for (std::size_t i = 0; i < joint_count_; ++i) {
        hold_position_[i] = static_cast<float>(measured_(static_cast<Eigen::Index>(i)));
    }

    base_ff_torque_.setZero();
    gravity_torque_.setZero();
    for (std::size_t i = 0; i < joint_count_; ++i) {
        factory->base_ff_torque_[i] = 0.0f;
    }
    factory->base_ff_active_.store(false, std::memory_order_relaxed);

    write_command(true);

    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        status_snapshot_                    = StatusSample{};
        status_snapshot_.feedforward.setZero(joint_count_);
        status_snapshot_.gravity.setZero(joint_count_);
        status_snapshot_.valid              = true;
    }

    RCLCPP_INFO(
        factory->node_->get_logger(),
        "base_ff_hold: 已锁存相对车体目标角，前馈增益 %.3f，等待首帧基座状态（话题 '%s'）",
        gain_, base_topic_.c_str());
    return true;
}

bool BaseFfHoldState::exit(const std::string& next_state) {
    (void)next_state;
    if (factory != nullptr) {
        for (auto& value : factory->base_ff_torque_) {
            value = 0.0f;
        }
        factory->base_ff_active_.store(false, std::memory_order_relaxed);
        factory->base_ff_channel_.store(static_cast<int>(FSMArmControlFactory::BaseFfChannel::kNone), std::memory_order_relaxed);
    }
    base_ff_torque_.setZero();
    return true;
}

const std::string& BaseFfHoldState::check_switch() const {
    if (factory == nullptr || factory->exp_state_name.empty() || factory->exp_state_name == fsm_name_) {
        return fsm_name_;
    }
    return factory->exp_state_name;
}

bool BaseFfHoldState::run(const rclcpp::Time& time) {
    if (factory == nullptr || factory->node_ == nullptr || factory->model_ == nullptr
        || factory->state_.size() != joint_count_ || factory->command_.size() != joint_count_
        || factory->base_ff_torque_.size() != joint_count_) {
        return false;
    }

    const int64_t now_ns = time.nanoseconds();

    BaseSample sample;
    if (!read_latest_base_sample(&sample) || sample.stamp_ns <= 0) {
        write_command(true);
        cache_status(false, false, 0.0, 0.0, now_ns);
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
            "base_ff_hold: 尚未收到基座状态（话题 '%s'），前馈置零并冻结指令", base_topic_.c_str());
        return true;
    }

    const int64_t age_ns = now_ns - sample.stamp_ns;
    if (age_ns > timeout_ns_ || age_ns < -timeout_ns_) {
        write_command(true);
        cache_status(false, false, 0.0, 0.0, now_ns);
        RCLCPP_ERROR_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 1000,
            "base_ff_hold: 基座状态已 %.1f ms 未更新（超时 %.0f ms），前馈置零并冻结指令",
            static_cast<double>(age_ns) / 1e6, static_cast<double>(timeout_ns_) / 1e6);
        return true;
    }

    const BaseSample state_sample = arm_controller::extrapolate_base_motion(sample, now_ns, max_extrapolation_ns_);

    // world 系加速度 → base 系（Pinocchio 模型的「world」就是基座系）。
    const Eigen::Matrix3d rotation_world_to_base = state_sample.orientation.toRotationMatrix().transpose();
    const Eigen::Vector3d linear_acceleration   = rotation_world_to_base * state_sample.linear_acceleration;
    const Eigen::Vector3d angular_velocity      = rotation_world_to_base * state_sample.angular_velocity;
    const Eigen::Vector3d angular_acceleration  = rotation_world_to_base * state_sample.angular_acceleration;
    if (!linear_acceleration.allFinite() || !angular_velocity.allFinite() || !angular_acceleration.allFinite()) {
        write_command(true);
        cache_status(true, false, 0.0, 0.0, now_ns);
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
            "base_ff_hold: 基座加速度/角速度含非有限值，本拍前馈置零");
        return true;
    }

    for (std::size_t i = 0; i < joint_count_; ++i) {
        measured_(static_cast<Eigen::Index>(i)) = factory->state_[i].position;
    }

    // 扩展 RNEA：固定基座模型 + a_base / α_base / ω×ω 惯性耦合项。
    const bool ff_ok  = factory->model_->base_motion_torque(
        measured_, linear_acceleration, angular_velocity, angular_acceleration, &base_ff_torque_);
    if (!ff_ok) {
        base_ff_torque_.setZero();
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), 2000,
            "base_ff_hold: 基座加速度前馈求解失败，本拍前馈置零");
    } else {
        for (std::size_t i = 0; i < joint_count_; ++i) {
            const auto index = static_cast<Eigen::Index>(i);
            base_ff_torque_(index) = mask_[i] ? gain_ * base_ff_torque_(index) : 0.0;
        }
        if (!base_ff_torque_.allFinite()) {
            base_ff_torque_.setZero();
        }
    }

    write_command(false);
    cache_status(true, true, linear_acceleration.norm(), angular_acceleration.norm(), now_ns);
    return true;
}

bool BaseFfHoldState::read_latest_base_sample(BaseSample* sample) {
    if (sample == nullptr || factory == nullptr || factory->base_motion_ == nullptr) {
        return false;
    }
    BaseSample fresh;
    if (factory->base_motion_->copy_latest(&fresh)) {
        if (fresh.stamp_ns > last_base_.stamp_ns) {
            last_base_ = fresh;
        }
    } else if (!factory->base_motion_->ready()) {
        return false;
    }
    *sample = last_base_;
    return sample->stamp_ns > 0;
}

void BaseFfHoldState::write_command(bool frozen) {
    if (factory == nullptr || factory->command_.size() != joint_count_ || hold_position_.size() != joint_count_
        || kp_.size() != joint_count_ || kd_.size() != joint_count_
        || factory->base_ff_torque_.size() != joint_count_) {
        return;
    }

    if (frozen) {
        base_ff_torque_.setZero();
    }

    const bool gravity_ok = gravity_.refresh(factory, joint_count_, fsm_name_.c_str());
    for (std::size_t i = 0; i < joint_count_; ++i) {
        auto& command    = factory->command_[i];
        command.position = hold_position_[i];
        command.velocity = 0.0f;
        command.torque   = gravity_ok ? gravity_.torque(i) : 0.0f;
        command.kp       = kp_[i];
        command.kd       = kd_[i];
        command.ki       = 0.0f;

        gravity_torque_(static_cast<Eigen::Index>(i)) = command.torque;
        factory->base_ff_torque_[i] =
            frozen ? 0.0f : static_cast<float>(base_ff_torque_(static_cast<Eigen::Index>(i)));
    }
    factory->base_ff_active_.store(!frozen, std::memory_order_relaxed);
    factory->base_ff_channel_.store(
        static_cast<int>(frozen ? FSMArmControlFactory::BaseFfChannel::kNone : FSMArmControlFactory::BaseFfChannel::kHold),
        std::memory_order_relaxed);
}

void BaseFfHoldState::cache_status(
    bool base_state_valid, bool feedforward_active, double linear_accel_norm, double angular_accel_norm, int64_t stamp_ns) {
    std::unique_lock<std::mutex> lock(status_mutex_, std::try_to_lock);
    if (!lock.owns_lock()) {
        return;
    }
    status_snapshot_.feedforward          = base_ff_torque_;
    status_snapshot_.gravity              = gravity_torque_;
    status_snapshot_.base_state_valid     = base_state_valid;
    status_snapshot_.feedforward_active   = feedforward_active;
    status_snapshot_.base_linear_accel_norm  = linear_accel_norm;
    status_snapshot_.base_angular_accel_norm = angular_accel_norm;
    status_snapshot_.stamp_ns             = stamp_ns;
    status_snapshot_.valid                = true;
}

void BaseFfHoldState::publish_status() {
    if (status_pub_ == nullptr || factory == nullptr || factory->node_ == nullptr) {
        return;
    }

    StatusSample snapshot;
    {
        std::lock_guard<std::mutex> lock(status_mutex_);
        if (!status_snapshot_.valid) {
            return;
        }
        snapshot = status_snapshot_;
    }

    status_msg_.header.stamp = rclcpp::Time(snapshot.stamp_ns);
    status_msg_.feedforward_torque.resize(joint_count_);
    status_msg_.gravity_torque.resize(joint_count_);
    status_msg_.saturation_count.resize(joint_count_);
    for (std::size_t i = 0; i < joint_count_; ++i) {
        status_msg_.feedforward_torque[i] =
            i < static_cast<std::size_t>(snapshot.feedforward.size()) ? snapshot.feedforward(static_cast<Eigen::Index>(i)) : 0.0;
        status_msg_.gravity_torque[i] =
            i < static_cast<std::size_t>(snapshot.gravity.size()) ? snapshot.gravity(static_cast<Eigen::Index>(i)) : 0.0;
        status_msg_.saturation_count[i] = i < factory->base_ff_saturation_count_.size()
                                              ? factory->base_ff_saturation_count_[i].load(std::memory_order_relaxed)
                                              : 0;
    }
    status_msg_.base_state_valid         = snapshot.base_state_valid;
    status_msg_.feedforward_active       = snapshot.feedforward_active;
    status_msg_.base_ff_gain             = gain_;
    status_msg_.max_resonance_hz         = max_resonance_hz_;
    status_msg_.base_linear_accel_norm   = snapshot.base_linear_accel_norm;
    status_msg_.base_angular_accel_norm  = snapshot.base_angular_accel_norm;
    status_pub_->publish(status_msg_);
}
