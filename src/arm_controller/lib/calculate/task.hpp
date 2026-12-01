#pragma once

#include <Eigen/Dense>

/**
 * @brief 任务空间约束模式
 *
 * - @c kFullPose：位置 3 维 + 姿态 3 维全部参与收敛（默认，6 维任务）；
 * - @c kPositionOnly：只约束 3 维位置，姿态误差与姿态雅可比行整体置零；
 * - @c kPositionAndToolAxis：位置 3 维 + 工具 z 轴方向 2 维，绕 z 轴的滚转不约束
 *   （投影方式与 @c set_roll_free 相同，但只对当前轨迹生效）。
 *
 * 6 维向量与 IKSolver 的尺寸断言始终不变，降维只在映射层显式完成。
 */
enum class PoseMode {
    kFullPose            = 0,
    kPositionOnly        = 1,
    kPositionAndToolAxis = 2,
};

class TaskMapping {
public:
    virtual ~TaskMapping() = default;

    /**
     * @brief 任务空间维度；六轴为 6，四轴为 4。
     *
     * IKSolver / ArmSolve / FSM 工作区都从这里取维度，不再写死 6。
     */
    virtual int task_dim() const = 0;

    /// 任务坐标中属于位置的分量个数（默认 3）。
    virtual Eigen::Index position_dim() const { return 3; }

    /**
     * @brief 任务坐标末尾有多少维**直接等于关节角**（默认 0）
     *
     * 四轴 @c xyz_q4 的第 4 维就是 joint4 关节角（不是位姿函数）。惯性保持这类
     * 「锁存一个 world 目标、每拍重算 base 系目标」的状态必须把这些维度与位姿维度
     * 分开处理：位姿维度每拍随基座重算，关节维度在进入时锁存、之后保持不变。
     *
     * 约定：这 @c joint_dim() 维依次对应**最后 joint_dim() 个关节**。
     */
    virtual Eigen::Index joint_dim() const { return 0; }

    // Map the model state to the user-defined task coordinates.
    virtual bool position_map(const Eigen::VectorXd& joint_pos, const Eigen::Isometry3d& pose, Eigen::VectorXd* task_position) = 0;

    /**
     * @brief 把模型几何雅可比映射为「任务误差对关节角导数」的相反数
     *
     * Gauss-Newton 的步长公式是 @c dq = (JᵀJ)⁻¹ Jᵀ e，其中 @c J = -∂e/∂q
     * （@c e 为任务误差，见 @ref error_map）。位置部分 @c e_p = p_t - p_c 给出
     * @c ∂e_p/∂q = -J_v，故 @c J = +J_v。
     *
     * **姿态部分不能直接照搬几何雅可比**：@c e_r = log(R_t R_cᵀ) 的时间导数为
     * @c de_r/dt = -J_r(ρ_e)·ω_c（右雅可比、带负号，@c ρ_e 是**误差**旋转向量），
     * 因此 @c J_rot = +J_r(ρ_e)·J_geom_rot。少了这一步等于默认 @c J_r = I，
     * 只在小误差下成立；误差接近 π 时线性化失准，逆解会停滞在判据之上再也降不下去
     * （项目 bugs.md 记录的 O5）。
     *
     * @param joint_pos     当前关节角
     * @param error         当前任务空间误差（由 @ref error_map 得到）
     * @param jacobian      模型几何雅可比
     * @param task_jacobian 输出：任务误差的 Gauss-Newton 雅可比
     * @return true 映射成功
     */
    virtual bool jacobian_map(
        const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& error, const Eigen::MatrixXd& jacobian,
        Eigen::MatrixXd* task_jacobian) = 0;

    /**
     * @brief 计算任务空间误差（目标 - 当前）
     *
     * **不能用 @c target - @c current 直接相减**：姿态若用旋转向量表示，它在
     * |rv| ≈ π 处是奇异的——rv 与 -rv 表示同一姿态，一旦目标与当前落在奇异点两侧，
     * 逐分量相减会得到 ≈2π 的巨大误差，逆解迭代随即发散（项目 bugs.md 记录的 A2）。
     *
     * 实现应把姿态误差算成**相对旋转** log(R_target · R_currentᵀ)，其结果恒在
     * [0, π] 内、连续、无奇异。
     *
     * @param target  目标任务空间坐标
     * @param current 当前任务空间坐标（由 @ref position_map 得到）
     * @param error   输出：与 @p target 同维度的任务空间误差
     * @return true 计算成功
     */
    virtual bool error_map(const Eigen::VectorXd& target, const Eigen::VectorXd& current, Eigen::VectorXd* error) = 0;

    /**
     * @brief 6 维位姿指令 -> 当前任务空间的目标坐标
     *
     * 消息契约固定为 [x, y, z, rx, ry, rz]，由控制器投影到当前映射的任务空间：
     * 六轴原样拷贝，四轴取 [x, y, z] + 当前 joint4 自转角。默认实现只做等长拷贝。
     */
    virtual bool target_from_pose(
        const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& pose, Eigen::VectorXd* target) const {
        (void)joint_pos;
        if (target == nullptr || pose.size() == 0 || target->size() != pose.size()) {
            return false;
        }
        *target = pose;
        return target->allFinite();
    }

    /**
     * @brief 切换「是否放弃绕工具轴的姿态控制」（5 维任务）
     *
     * 实机末端回转关节没有电机（joint6 机械锁死），实际自由度只有 5：
     * 位置 3 维 + 工具指向 2 维，绕工具轴的滚转不可控。此时把误差里沿工具轴的
     * 分量投影掉，6 维向量依旧保留（IKSolver 的尺寸断言不变），但姿态部分秩为 2。
     *
     * @param roll_free true = 5 维任务（不控滚转）；false = 6 维任务（默认）
     * @note 默认实现什么都不做，只有支持降维的映射需要重写。
     */
    virtual void set_roll_free(bool /*roll_free*/) {
    }

    /// 当前是否工作在降维（5 维）模式
    virtual bool roll_free() const {
        return false;
    }

    /**
     * @brief 切换任务空间约束模式（按轨迹下发，仅标量赋值，可在实时路径调用）
     * @note 默认实现保持 6 维任务；只有支持投影的映射需要重写。
     */
    virtual void set_pose_mode(PoseMode mode) {
        (void)mode;
    }

    /// 当前任务空间约束模式
    virtual PoseMode pose_mode() const {
        return PoseMode::kFullPose;
    }
};
