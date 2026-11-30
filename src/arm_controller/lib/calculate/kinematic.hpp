#pragma once

#include "modelbase.hpp"
#include "task.hpp"
#include <Eigen/Dense>
#include <memory>

/**
 * @brief 阻尼最小二乘逆解器（信赖域 + Levenberg-Marquardt）
 *
 * 迭代策略：
 * -# 用 Levenberg-Marquardt 步 `(JᵀJ + λI)⁻¹Jᵀe` 求步长，λ 随接受/拒绝自适应；
 * -# 用信赖域限制步长范数：步长超过半径就按比例缩回，避免接近奇异时算出巨大步长
 *    再被硬截断导致来回震荡；
 * -# 只有实际误差下降才接受该步，否则缩小信赖域并增大 λ 重试。
 *
 * 参数集中在 @ref Tuning，默认值由离线基准扫描得到（见 tools/ik_benchmark.cpp）。
 */
class IKSolver {
public:
    /**
     * @brief 迭代参数
     *
     * 做成可运行时修改是为了能用离线基准扫描参数；控制器只在启动时使用默认值。
     */
    struct Tuning {
        /**
         * @brief 收敛判据：任务空间误差范数
         *
         * 这是一个「米 + 弧度」混合的 6 维范数，判据不能按纯数值精度来定：
         * - 双精度下迭代会停在 1e-6 量级（舍入 + 雅可比条件数）；
         * - 更关键的是目标位姿往往与控制器自身正解存在微小不一致——任务层经 TF
         *   读取的末端位姿、实机上的标定误差，都会让目标落在可达集之外一点点，
         *   此时误差无论如何都降不到零。实测该不一致约 1.5e-4。
         *
         * 取 1e-3 对应 1 mm / 0.057°，对机械臂控制足够，且给上述不一致留出余量。
         */
        double tolerance{1e-3};
        int max_iterations{200};     ///< 最大迭代次数

        double lambda_initial{1e-2}; ///< LM 阻尼初值（由离线基准扫描确定，见 tools/ik_benchmark.cpp）
        double lambda_up{10.0};      ///< 步被拒绝时的放大倍数
        double lambda_down{0.1};     ///< 步被接受时的缩小倍数
        double lambda_min{1e-9};     ///< LM 阻尼下限
        double lambda_max{1e6};      ///< LM 阻尼上限

        double trust_initial{1.0};   ///< 信赖域半径初值（关节空间范数，弧度；由基准扫描确定）
        double trust_grow{2.0};      ///< 步被接受时的放大倍数
        double trust_shrink{0.25};   ///< 步被拒绝时的缩小倍数
        double trust_min{1e-6};      ///< 信赖域半径下限
        double trust_max{1.0};       ///< 信赖域半径上限

        /**
         * @brief 关节限位容差（弧度）
         *
         * 实测关节角可能略微超出 URDF 限位（柔性、噪声、仿真的软约束）。
         * 限位截断留出该余量，否则「当前位形」本身会变成不可达目标。
         */
        double joint_limit_slack{1e-2};
    };

    /// @return 全局迭代参数（可修改，用于离线调参）
    static Tuning& tuning();

    /**
     * @brief 逆解结果
     *
     * 只返回 `bool` 时无法区分「目标不可达」与「数值失败」：两者在日志里都表现为
     * 一句「逆解失败」，操作者看不出是哪一种，也就无从判断该改目标还是该查求解器
     * （docs/bugs.md O2）。
     */
    enum class SolveResult {
        Converged, ///< 残余已在 @ref Tuning::tolerance 以内；5 维模式下也可以是「收敛判据没达到、但通过判据达到」的放宽解
        Unreachable, ///< 迭代结束（停滞或次数用尽）时残余仍超判据：目标没有达到，通常意味着落在可达集之外
        Failed, ///< 数值失败（输入非法、雅可比不可用、步长非有限），可达性未知
    };

    IKSolver(std::shared_ptr<ModelBase> robot, std::shared_ptr<TaskMapping> task_mapping);

    /// 当前任务空间维度（取自 TaskMapping）。
    int task_dim() const { return task_dim_; }

    /**
     * @brief 求解逆运动学
     * @param target    任务空间目标（6 维）
     * @param joint_pos 既作输入又作输出：输入为迭代初值（应传当前实测关节角），
     *                  求解失败时内容保持不变
     * @return @ref SolveResult，只有 Converged 表示残余已进入判据
     * @note 判据是任务空间误差范数。目标落在可达集之外时误差降不到零，迭代会在
     *       可达集边界停滞，此时返回 @ref SolveResult::Unreachable 并用
     *       @ref last_error_norm 给出「最近可达位姿离目标还有多远」。
     */
    SolveResult solve(const Eigen::VectorXd& target, Eigen::VectorXd& joint_pos);

    /**
     * @brief 设置求解选项（只做标量赋值，可在实时路径每周期调用）
     * @param tolerance position-only / position-and-axis 模式使用的位置容差（米）；
     *                  <= 0 表示沿用 Tuning::tolerance
     * @param axis_tolerance position-and-axis 模式的工具 z 轴角**收敛**容差（弧度）：
     *                  迭代一进入该值就返回 Converged，精度优先；
     *                  <= 0 表示不启用分离判据，仍用单一误差范数
     * @param nullspace_weight 零空间「就近」偏好权重；0 = 关闭
     * @param axis_accept_tolerance 工具 z 轴的**通过**容差（弧度，应 >= axis_tolerance）：
     *                  迭代跑完仍未进入收敛容差时，用它做最后一次判定；<= 0 表示
     *                  与 axis_tolerance 相同（严格行为）
     * @param position_accept_tolerance 位置的**通过**容差（米，应 >= tolerance）：
     *                  迭代跑完仍未进入收敛容差时，停滞点（最近可达位姿）的位置误差
     *                  在该值以内同样判为成功；<= 0 表示与 tolerance 相同（严格行为）。
     *                  6 维混合范数模式不使用它。
     * @note 五个值都是 IKSolver 实例状态，调用方须在每次 solve() 之前按当前轨迹模式设好。
     */
    void set_solve_options(double tolerance, double axis_tolerance, double nullspace_weight,
                           double axis_accept_tolerance = 0.0, double position_accept_tolerance = 0.0);

    /**
     * @brief 限制单次 solve() 的迭代上限（<= 0 表示沿用 @ref Tuning::max_iterations）
     *
     * 默认 200 次是给「离目标较远、需要大范围收敛」的调用方准备的；像 inertial_hold
     * 这种每拍热启动（初值就是上一拍的解）的场合，相邻两拍的目标只差毫米级，1~3 次
     * 就能收敛，而 200 次的上限在极端位形下会吃满整个 2 ms 控制周期。
     *
     * @note 这是求解器实例状态，由调用方负责在离开该使用场景时恢复为 0。
     */
    void set_iteration_limit(int limit);

    /**
     * @brief 设置零空间偏好的参考位形（轨迹起点关节角）
     *
     * 控制器每个周期都会用「当前实测关节角」重新调用 solve()，若偏好参考也跟着
     * 每周期重置，就退化成「偏好当前位形」，抑制不了沿轨迹累积的姿态漂移。
     * 轨迹开始时设置一次、整条轨迹复用，才是「就近」的正确语义。
     * @note 只写入构造期已分配的 buffer，不做动态分配。
     */
    void set_posture_reference(const Eigen::VectorXd& reference);

    /// 清除参考位形，回到「以本次 solve 的初值为参考」
    void clear_posture_reference();

    /**
     * @brief 任务误差的 Gauss-Newton 雅可比
     * @param joint_pos     当前关节角
     * @param error         当前任务空间误差（见 @ref TaskMapping::error_map）
     * @param task_jacobian 输出：6 × dof
     */
    bool jacobian(const Eigen::VectorXd& joint_pos, const Eigen::VectorXd& error, Eigen::MatrixXd* task_jacobian);

    /**
     * @brief 任务坐标雅可比（误差取零）
     *
     * 用于速度映射等不做迭代线性化的场合。误差为零时右雅可比退化为单位阵，
     * 等价于直接把几何雅可比当任务雅可比。
     */
    bool jacobian(const Eigen::VectorXd& joint_pos, Eigen::MatrixXd* task_jacobian);

    bool task_position(const Eigen::VectorXd& joint_pos, Eigen::VectorXd* task_position);

    /// @return 上一次 solve() 结束时的任务空间误差范数，用于诊断
    double last_error_norm() const {
        return last_error_norm_;
    }

    /// @return 上一次 solve() 结束时误差的位置分量范数（米），用于诊断
    double last_position_error_norm() const {
        return last_position_error_norm_;
    }

    /// @return 上一次 solve() 结束时误差的姿态分量范数（弧度；5 维模式下即工具轴角误差），用于诊断
    double last_axis_error_norm() const {
        return last_axis_error_norm_;
    }

    /// @return 上一次 solve() 实际使用的迭代次数，用于诊断
    int last_iterations() const {
        return last_iterations_;
    }

    /// @return 上一次 solve() 是否只在放宽的通过容差下才判为成功
    ///         （true = 没达到收敛判据，靠 axis_accept_tolerance 兜底）
    bool last_used_relaxed_axis() const {
        return last_relaxed_axis_;
    }

    /// @return 上一次 solve() 是否靠位置**通过**容差才判成功
    ///         （true = 没达到位置收敛判据，停在最近可达位姿上）
    bool last_used_relaxed_position() const {
        return last_relaxed_position_;
    }

    /// @return 上一次 solve() 的结果，用于区分「不可达」与「数值失败」
    SolveResult last_result() const {
        return last_result_;
    }

private:
    /// 计算给定关节角下的任务空间误差
    bool evaluate_error(const Eigen::VectorXd& target, const Eigen::VectorXd& joint_pos, Eigen::VectorXd* error);

    /// 记录一次误差诊断（总范数 + 位置/姿态分量）
    void record_error(const Eigen::VectorXd& error);

    struct Workspace {
        Eigen::VectorXd solution;
        Eigen::VectorXd current;
        Eigen::VectorXd error;
        Eigen::VectorXd zero_error;         ///< 速度映射路径用的零误差（右雅可比退化为单位阵）
        Eigen::VectorXd trial;
        Eigen::VectorXd trial_error;
        Eigen::VectorXd rhs;
        Eigen::VectorXd joint_step;
        Eigen::VectorXd seed;               ///< 本次 solve 的初值，作为零空间偏好的参考位形
        Eigen::VectorXd posture_step;       ///< 偏好方向 w
        Eigen::VectorXd task_posture_step;  ///< J·w（6 维）
        Eigen::VectorXd rhs_posture;        ///< Jᵀ·(J·w)
        Eigen::VectorXd joint_step_posture; ///< J⁺·(J·w)
        Eigen::MatrixXd geometric_jacobian;
        Eigen::MatrixXd task_jacobian;
        Eigen::MatrixXd hessian;
        Eigen::LDLT<Eigen::MatrixXd> ldlt;
    };

    std::shared_ptr<ModelBase> robot_;
    std::shared_ptr<TaskMapping> task_mapping_;
    int task_dim_{6}; ///< 当前任务空间维度，取自 TaskMapping
    Workspace workspace_;
    double last_error_norm_{0.0};
    double last_position_error_norm_{0.0};  ///< 位置分量范数（米）
    double last_axis_error_norm_{0.0};      ///< 姿态分量范数（弧度）
    int last_iterations_{0};
    SolveResult last_result_{SolveResult::Failed};
    bool last_relaxed_position_{false}; ///< 上次成功的位置部分是否靠位置通过容差兜底
    bool last_relaxed_axis_{false};     ///< 上次成功的工具轴部分是否靠轴通过容差兜底

    double tolerance_override_{0.0};            ///< >0 时替代 Tuning::tolerance（position-only 用纯位置米数）
    double axis_tolerance_override_{0.0};       ///< >0 时启用位置/工具轴分离判据（收敛判据）
    double axis_accept_tolerance_{0.0};         ///< >0 时工具轴的通过容差（>= 收敛容差）；迭代结束后的放宽判定
    double position_accept_tolerance_{0.0};     ///< >0 时位置的通过容差（米，>= 收敛容差）；迭代结束后的放宽判定
    double nullspace_weight_{0.0};          ///< 0 = 关闭零空间就近偏好
    int iteration_limit_override_{0};       ///< > 0 时替代 Tuning::max_iterations（单次 solve 生效）
    Eigen::VectorXd posture_reference_;     ///< 轨迹起点关节角（构造期分配）
    bool has_posture_reference_{false};
};
