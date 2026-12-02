#pragma once

#include "task.hpp"

/**
 * @brief 4 自由度机械臂的任务空间映射：[x, z, 工具 -x 偏航, 工具 -x 俯仰]
 *
 * 4 轴臂的 6 维几何雅可比秩恒为 4。实测 y 方向位置几乎不可控（雅可比 y 行只有
 * joint3/joint4 的 -0.058/-0.043），而工具 -x 指向的雅可比 rank=3——所以让出 y，
 * 用 x、z 加工具指向的两个角，恰好张成 4 维且雅可比满秩（cond≈19.7）。
 *
 * 四个坐标：
 * - x, z：link4 原点的基座系 x/z（y 被让出、静默忽略）；
 * - yaw：工具 -x 相对基准 (-1,0,0) 绕世界 +z 的旋转角；
 * - pitch：工具 -x 偏离水平面的仰角。
 *
 * 工具 -x 是吸盘实际朝向（MJCF ee_site 在 link4 的 -x 方向 116.5 mm）。
 * joint4 绕 link4 的 +z 轴，直接改变 -x 指向——所以第 4 维不再锁存 q4，
 * 而是并入指向一起控。
 *
 * 消息契约不变：任务层仍发 6 维位姿 [x,y,z,rx,ry,rz]，由本映射投影。
 */
class XZAxis2DTaskMapping : public TaskMapping {
public:
    XZAxis2DTaskMapping();

    int task_dim() const override { return 4; }

    /// 前 2 维是位置（x,z），后 2 维是工具指向角（yaw,pitch）。
    Eigen::Index position_dim() const override { return 2; }

    /// 没有维度直接等于关节角（q4 已并入指向）。
    Eigen::Index joint_dim() const override { return 0; }

    bool position_map(const Eigen::VectorXd& joint_pos,
                      const Eigen::Isometry3d& pose,
                      Eigen::VectorXd* task_position) override;

    bool jacobian_map(const Eigen::VectorXd& joint_pos,
                      const Eigen::VectorXd& error,
                      const Eigen::MatrixXd& jacobian,
                      Eigen::MatrixXd* task_jacobian) override;

    bool error_map(const Eigen::VectorXd& target,
                   const Eigen::VectorXd& current,
                   Eigen::VectorXd* error) override;

    bool target_from_pose(const Eigen::VectorXd& joint_pos,
                          const Eigen::VectorXd& pose,
                          Eigen::VectorXd* target) const override;

private:
    /// 工具 -x 在 URDF 零位形下的世界方向（基准）。
    static Eigen::Vector3d reference_direction();

    /// position_map 每拍写入当前工具 -x 世界方向，jacobian_map 读取。
    /// IKSolver 保证在求雅可比前先调用 position_map，故缓存与迭代点同步。
    Eigen::Vector3d cached_n_{Eigen::Vector3d::UnitX()};
    bool direction_valid_{false};
};
