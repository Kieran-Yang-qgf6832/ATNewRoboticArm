#pragma once

#include "arm_fsm_common.hpp"

/**
 * @brief 保持路径的重力前馈（docs/bugs.md O6 / O7）
 *
 * \c reset / \c idel 与所有 \c write_hold_command() 保持路径共用同一套补偿：用 RNEA
 * 在 \c dq = ddq = 0 下算出重力力矩，写入 \c command.torque 作为力矩前馈。
 *
 * 没有它时保持只剩 kp 的刚度，静差为 τ/kp：零位姿下 joint4 约 0.124 rad，复位永远
 * 达不到 \c reset_tolerance（O6）；\c cart_traj / \c joint_traj / \c admittance 在
 * 等待轨迹到达的约 0.9 s 里 joint4 会先塌陷约 0.089 rad（5.1°），**笛卡尔运动的
 * 起点因此不是指令要求的位姿且没有任何提示**（O7）。
 *
 * 实时约束：buffer 只在 \c initialize()（构造阶段）分配；\c refresh() 只读写已分配
 * 内存、不做动态分配，可在 \c run() 中每周期调用。求解失败（模型不可用 / 抛异常 /
 * 结果非有限值）时 \c refresh() 返回 false 并打限流 WARN，调用方退回 \c torque = 0
 * ——即退化为无补偿的行为，有静差但不会失控。
 *
 * @see compute_gravity_torque
 */
class HoldGravityFeedforward {
public:
    /**
     * @brief 构造阶段调用一次：读参数、打诊断日志、按关节数分配 buffer
     * @param factory     状态机工厂
     * @param joint_count 关节数
     * @param state_name  状态名，仅用于日志
     */
    void initialize(FSMArmControlFactory* factory, std::size_t joint_count, const char* state_name);

    /**
     * @brief 按当前实测关节角重算重力力矩
     * @return 补偿可用返回 true；否则调用方应退回 torque = 0
     */
    bool refresh(FSMArmControlFactory* factory, std::size_t joint_count, const char* state_name);

    /// 第 index 个关节的重力前馈力矩；补偿不可用时返回 0
    float torque(std::size_t index) const;

    /// 是否启用（控制器参数 gravity_compensation）
    bool enabled() const {
        return enabled_;
    }

private:
    bool enabled_{true};        ///< 是否启用，来自参数 gravity_compensation
    double scale_{1.0};         ///< 前馈缩放，来自参数 gravity_compensation_scale
    bool available_{false};     ///< 最近一次 refresh 是否成功
    Eigen::VectorXd joint_pos_; ///< 当前关节角，RNEA 输入
    Eigen::VectorXd zero_;      ///< 全零向量，充当 RNEA 的 dq / ddq
    Eigen::VectorXd torque_;    ///< 空载重力补偿力矩，RNEA 输出
    Eigen::VectorXd payload_torque_; ///< 末端负载重力力矩
    double payload_scale_{1.0};      ///< 负载项缩放，与 gravity_compensation_scale 同步
};
