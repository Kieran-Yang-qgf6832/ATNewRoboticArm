#include "arm_fsm_helpers.hpp"
#include "arm_fsm_factory.hpp"
#include "log_throttle.hpp"

#include <algorithm>
#include <cmath>

#include <rclcpp/rclcpp.hpp>

namespace arm_fsm_detail {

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
                factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleSlow,
                "%s: 重力补偿求解失败，本次退回纯 kp 保持（会有重力静差）", state_name);
            return false;
        }
    } catch (const std::exception& error) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleSlow, "%s: 重力补偿抛出异常：%s，本次退回纯 kp 保持", state_name,
            error.what());
        return false;
    }

    if (!gravity_torque->allFinite()) {
        RCLCPP_WARN_THROTTLE(
            factory->node_->get_logger(), *factory->node_->get_clock(), arm_log::kThrottleSlow, "%s: 重力补偿结果非有限值，本次退回纯 kp 保持", state_name);
        return false;
    }

    return true;
}

bool accumulate_payload_torque(
    FSMArmControlFactory* factory, const Eigen::VectorXd& q, const Eigen::VectorXd& dq, const Eigen::VectorXd& ddq,
    Eigen::VectorXd* joint_torque, double sign) {
    if (factory == nullptr || factory->model_ == nullptr || factory->payload_state_ == nullptr || joint_torque == nullptr) {
        return false;
    }
    PayloadParams payload;
    double scale = 1.0;
    if (!factory->payload_state_->snapshot(&payload, &scale) || !payload.valid) {
        return true;
    }
    if (factory->payload_torque_buffer_.size() != joint_torque->size()) {
        return false;
    }
    if (!factory->model_->payload_torque(q, dq, ddq, payload, &factory->payload_torque_buffer_)) {
        return false;
    }
    joint_torque->noalias() += factory->payload_torque_buffer_ * (sign * scale);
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
 * @brief 把消息里的 6 维位姿轨迹投影成当前任务空间的轨迹
 *
 * 消息契约固定为 [x, y, z, rx, ry, rz]，由 TaskMapping 投影：六轴原样拷贝，
 * 四轴取 [x, y, z] + seed 里的 joint4 自转角。在订阅回调（非实时线程）调用。
 */
bool load_task_trajectory_from_message(
    const TaskMapping& mapping, const Eigen::VectorXd& seed, const std::vector<robot_msgs::msg::Vector>& points,
    const std::vector<float>& seconds, Trajectory* traj, Eigen::VectorXd* task_point, std::string* why) {
    const auto fail = [why](const std::string& message) {
        if (why != nullptr) {
            *why = message;
        }
        return false;
    };

    if (traj == nullptr || task_point == nullptr || points.empty() || seconds.size() != points.size()
        || points.size() > traj->capacity()) {
        return fail("trajectory message is empty, too long, or has inconsistent timestamps");
    }

    const auto task_dim = static_cast<std::size_t>(mapping.task_dim());
    if (task_dim == 0 || task_point->size() != static_cast<Eigen::Index>(task_dim)) {
        return fail("task space dimension is not initialized");
    }

    traj->clear();
    Eigen::VectorXd pose(6);
    std::vector<float> position(task_dim);
    for (std::size_t i = 0; i < points.size(); ++i) {
        if (points[i].pos.size() != 6) {
            return fail("cartesian trajectory points must be 6D poses [x, y, z, rx, ry, rz]");
        }
        if (seconds[i] < 0.0f || !std::isfinite(seconds[i])) {
            return fail("trajectory timestamps must be finite and non-negative");
        }
        for (int k = 0; k < 6; ++k) {
            pose(k) = points[i].pos[k];
        }
        if (!mapping.target_from_pose(seed, pose, task_point)) {
            return fail("failed to project the 6D pose onto the task space");
        }
        for (std::size_t k = 0; k < task_dim; ++k) {
            position[k] = static_cast<float>((*task_point)(static_cast<Eigen::Index>(k)));
        }

        std::vector<float> velocity;
        std::vector<float> acceleration;
        if (!points[i].vel.empty() || !points[i].acc.empty()) {
            if (task_dim != 6) {
                return fail("the 4-DOF task space does not accept velocity/acceleration feedforward");
            }
            velocity     = points[i].vel;
            acceleration = points[i].acc;
        }
        if (!traj->add_point(
                position, velocity, acceleration, rclcpp::Duration(std::chrono::duration<double>(seconds[i])))) {
            return fail("failed to append a trajectory point");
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

}  // namespace arm_fsm_detail
