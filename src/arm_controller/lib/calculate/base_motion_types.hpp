/**
 * @file base_motion_types.hpp
 * @brief 基座运动样本的共享数据类型与外推工具
 *
 * 放在 lib/calculate 下是因为它属于「纯数学词汇」：位姿补偿（BaseCompensator）与
 * 基座状态订阅（BaseMotionProvider）都用它，而前者不该反向依赖 arm/ 下的基础设施。
 */

#pragma once

#include <cstdint>

#include <Eigen/Dense>

namespace arm_controller {

/**
 * @brief 基座状态的一帧快照（world 系）
 *
 * 位置/姿态是 `T_world_base`；线速度、角速度、线加速度、角加速度都在 world 系下，
 * 由仿真侧插件解析求导给出，不是差分。
 */
struct BaseMotionSample {
    int64_t stamp_ns{0};                                             ///< 消息时间戳（ns）
    Eigen::Vector3d position{Eigen::Vector3d::Zero()};                ///< world 系平移
    Eigen::Quaterniond orientation{Eigen::Quaterniond::Identity()};   ///< base → world
    Eigen::Vector3d linear_velocity{Eigen::Vector3d::Zero()};         ///< world 系线速度
    Eigen::Vector3d angular_velocity{Eigen::Vector3d::Zero()};        ///< world 系角速度
    Eigen::Vector3d linear_acceleration{Eigen::Vector3d::Zero()};     ///< world 系线加速度
    Eigen::Vector3d angular_acceleration{Eigen::Vector3d::Zero()};    ///< world 系角加速度
    bool motion_active{false};                                       ///< 基座轨迹是否已启动
};

/**
 * @brief 按时间戳用 v/a 把样本外推到 @p now_ns，外推量受 @p max_extrapolation_ns 限幅
 *
 * 二次外推（位置与姿态各含 0.5·a·t² 项）。限幅而不是拒绝：断流时宁可少推一点，
 * 也不要让参考随外推无声发散。
 */
inline BaseMotionSample extrapolate_base_motion(
    const BaseMotionSample& sample, int64_t now_ns, int64_t max_extrapolation_ns) {
    BaseMotionSample out = sample;

    int64_t dt_ns = now_ns - sample.stamp_ns;
    if (dt_ns < 0) {
        dt_ns = 0;
    }
    if (max_extrapolation_ns > 0 && dt_ns > max_extrapolation_ns) {
        dt_ns = max_extrapolation_ns;
    }
    const double dt = static_cast<double>(dt_ns) * 1e-9;

    out.position = sample.position + sample.linear_velocity * dt + 0.5 * sample.linear_acceleration * dt * dt;
    const Eigen::Vector3d dtheta = sample.angular_velocity * dt + 0.5 * sample.angular_acceleration * dt * dt;
    const double angle           = dtheta.norm();
    if (angle > 1e-12) {
        const Eigen::Quaterniond delta(Eigen::AngleAxisd(angle, dtheta / angle));
        out.orientation = (delta * sample.orientation).normalized();
    }
    out.stamp_ns = now_ns;
    return out;
}

}  // namespace arm_controller
