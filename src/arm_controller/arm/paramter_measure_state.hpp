#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 参数辨识状态
 *
 * 通过激励轨迹采集机械臂动力学数据，用于参数辨识。
 * 支持傅里叶激励轨迹生成、数据采集和 CSV 保存。
 *
 * @note 只能从空闲状态进入，且只能切换到空闲状态
 * @warning 辨识过程中机械臂会自动运动，请确保工作空间安全
 * @see ExcitationTrajectory
 * @see ParamterIdentify
 */
class ParamterMeasureState : public FSM {
public:
    /**
     * @brief 测量阶段枚举
     */
    enum class MeasurePhase {
        WaitingForTrajectory, ///< 等待轨迹生成
        MovingToStart,        ///< 移动到起始位置
        ExecutingTrajectory,  ///< 执行激励轨迹
        HoldingEnd,           ///< 保持末端位置
    };

    /**
     * @brief 构造函数
     * @param name 状态名称
     * @param ctx  上下文指针
     * @throws std::bad_any_cast 当 ctx 无法转换时抛出
     */
    ParamterMeasureState(const std::string& name, std::any ctx);

    /**
     * @brief 进入状态时调用
     * @param last_state 上一个状态名称，必须为 "idel"
     * @param time       进入时刻
     * @return true 进入成功；false 表示前置条件不满足
     */
    bool enter(const std::string& last_state, const rclcpp::Time& time) override;

    /**
     * @brief 离开状态时调用
     * @param next_state 下一个状态名称
     * @return 仅当 next_state 为 "idel" 时返回 true
     */
    bool exit(const std::string& next_state) override;

    /**
     * @brief 检查是否需要切换状态
     * @return 测量完成且收到切换到 "idel" 指令时返回 "idel"
     */
    const std::string& check_switch() const override;

    /**
     * @brief 状态运行时周期性调用
     * @param time 当前时间
     * @return true 运行正常；false 表示求解失败或数据异常
     * @note 按阶段执行：等待轨迹生成 -> 移动到起始位置 -> 执行激励轨迹 -> 保持末端位置
     */
    bool run(const rclcpp::Time& time) override;

private:
    FSMArmControlFactory* factory{nullptr};                       ///< 状态机工厂指针
    std::size_t joint_count_{0};                                  ///< 关节数量
    std::shared_ptr<ExcitationTrajectory> excitation_trajectory_; ///< 激励轨迹生成器
    std::unique_ptr<ParamterIdentify> paramter_identify_;         ///<

    std::atomic_bool trajectory_generation_failed_{false};
    Trajectory move_to_start_trajectory_;
    Point move_to_start_point_;
    Point start_point_;                                           // run() 内构造 move_to_start 轨迹起点用的预分配 buffer
    Point end_point_;                                             // run() 内构造 move_to_start 轨迹终点用的预分配 buffer
    std::vector<float> hold_position_;
    std::vector<float> default_kp_;
    std::vector<float> default_kd_;
    std::vector<double> default_kp_param_;
    std::vector<double> default_kd_param_;
    Eigen::VectorXd target_position_;
    Eigen::VectorXd excitation_start_position_;
    Eigen::VectorXd excitation_end_position_;
    Eigen::VectorXd measured_position_;
    Eigen::VectorXd measured_velocity_;
    Eigen::VectorXd measured_acceleration_;                       ///< 真实关节加速度（O8），来自 state interface
    Eigen::VectorXd measured_torque_;
    // O8 时间对齐用：上一拍的位置/速度/时间。MuJoCo 的 qacc 对应**步进前**的状态，
    // 必须延后一拍与它配对，刚体方程才成立（残差 0.25% -> 0.0003%）。
    Eigen::VectorXd prev_position_;
    Eigen::VectorXd prev_velocity_;
    double prev_time_{0.0};
    bool has_prev_sample_{false};
    rclcpp::Time measure_start_time_;
    rclcpp::Time phase_start_time_;
    std::string measure_csv_file_path_{"measured_for_identification.csv"};
    double trajectory_period_{10.0};
    double move_to_start_duration_{3.0};
    double measure_record_sample_rate_{500.0};
    int trajectory_repeat_cnt_{1};
    bool measure_done_{false};
    bool csv_save_requested_{false};
    bool record_full_warned_{false}; ///< 记录缓冲区写满只告警一次
    MeasurePhase measure_phase_{MeasurePhase::HoldingEnd};
};
