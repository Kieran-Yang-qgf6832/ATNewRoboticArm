/**
 * @file base_compensator.hpp
 * @brief 把「锚点时刻基座系」下的笛卡尔目标补偿到当前基座系
 *
 * 语义：进入 cart_traj 时快照 `T_world_base(0)`（锚点），之后每拍把规划轨迹的
 * 基座系目标冻结在 world，再换算回当前基座系交给 IK：
 *
 * ```
 * T_target_world = T_world_base(0) · T_target_planned
 * T_target_base  = T_world_base(t)⁻¹ · T_target_world
 * ```
 *
 * 速度与加速度必须一起补偿：`ArmSolve::inverse_dynamic()` 会用它们经 `J⁻¹` 映射出
 * 关节速度/加速度再算 RNEA，只补位姿不补速度等于让逆动力学前馈算错。需要的二阶项：
 * 欧拉项 `α×r`、向心项 `ω×(ω×r)`、科氏项 `2ω×v_rel`。
 *
 * @note 任务向量约定为 `[x, y, z, rv_x, rv_y, rv_z]`（旋转向量），与
 *       `Default6DofTaskSpaceMapping` 一致；速度/加速度按 `[v, ω]` / `[a, α]`
 *       解释（与现有 `inverse_dynamic` 的用法一致）。
 */

#pragma once

#include <Eigen/Dense>

#include "base_motion_types.hpp"

namespace arm_controller {

/**
 * @brief 把 6 维任务向量 `[p, rv]` 转成等距变换
 * @note 旋转向量接近 0 时按单位旋转处理，避免除零
 */
Eigen::Isometry3d task_pose_to_isometry(const Eigen::VectorXd& pose);

/**
 * @brief 把等距变换转成 6 维任务向量 `[p, rv]`
 * @note 角度接近 0 时旋转分量直接置零，与 `position_map` 的约定一致
 */
Eigen::VectorXd isometry_to_task_pose(const Eigen::Isometry3d& pose);

/**
 * @class BaseCompensator
 * @brief 持有 world 锚点，把规划目标补偿到当前基座系
 */
class BaseCompensator {
public:
    /// 清除锚点（退出状态、或需要重新锚定时调用）
    void reset() {
        anchor_   = Eigen::Isometry3d::Identity();
        anchored_ = false;
    }

    /**
     * @brief 用一帧基座样本建立 world 锚点
     * @return 样本位姿非有限值时返回 false，锚点保持未建立
     */
    bool set_anchor(const BaseMotionSample& sample) {
        Eigen::Isometry3d anchor = Eigen::Isometry3d::Identity();
        anchor.translation()     = sample.position;
        anchor.linear()          = sample.orientation.toRotationMatrix();
        if (!anchor.matrix().allFinite()) {
            return false;
        }
        anchor_   = anchor;
        anchored_ = true;
        return true;
    }

    bool anchored() const { return anchored_; }
    const Eigen::Isometry3d& anchor() const { return anchor_; }

    /**
     * @brief 把锚点系下的目标补偿到当前基座系
     *
     * @param pose_planned 规划目标 `[p, rv]`（锚点时刻基座系）
     * @param vel_planned  规划速度 `[v, ω]`（锚点时刻基座系）
     * @param acc_planned  规划加速度 `[a, α]`（锚点时刻基座系）
     * @param base         当前基座样本（world 系位姿与 v/a，调用方负责外推）
     * @param[out] pose_out / vel_out / acc_out 当前基座系下的补偿结果
     * @return 未建立锚点、尺寸不符或结果非有限值时返回 false
     *
     * @note 不分配内存：输出缓冲由调用方预分配（6 维）。
     */
    bool compensate(const Eigen::VectorXd& pose_planned, const Eigen::VectorXd& vel_planned, const Eigen::VectorXd& acc_planned,
                    const BaseMotionSample& base, Eigen::VectorXd* pose_out, Eigen::VectorXd* vel_out,
                    Eigen::VectorXd* acc_out) const;

private:
    Eigen::Isometry3d anchor_{Eigen::Isometry3d::Identity()};
    bool anchored_{false};
};

}  // namespace arm_controller
