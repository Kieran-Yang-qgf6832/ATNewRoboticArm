#pragma once

#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"

/**
 * @brief 机械臂复位状态
 *
 * 控制机械臂从当前位置平滑移动到预设的复位位置。支持可配置的
 * 复位时长和到位容差。复位完成后自动切换到空闲状态。
 *
 * 兜底：复位时长结束后再等待 @c reset_settle 秒仍未全部到位（例如重力静差大于
 * 容差），会打一条 WARN 并强制切回 @c idel，避免 FSM 永久卡在复位状态、静默
 * 吞掉后续所有 @c exp_state 请求。
 *
 * @warning 只能从空闲状态（idel）进入复位状态
 * @note 复位过程中使用线性插值生成轨迹
 *
 * @see IDELState
 */
class ResetState : public FSM {
public:
    /**
     * @brief 构造函数
     * @param name 状态名称
     * @param ctx  上下文指针
     * @throws std::bad_any_cast 当 ctx 无法转换时抛出
     */
    ResetState(const std::string& name, std::any ctx);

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
     * @return 复位完成时返回 "idel"，否则返回当前状态名
     */
    const std::string& check_switch() const override;

    /**
     * @brief 状态运行时周期性调用
     * @param time 当前时间
     * @return true 运行正常；false 表示工厂未就绪
     */
    bool run(const rclcpp::Time& time) override;

private:
    FSMArmControlFactory* factory{nullptr};     ///< 状态机工厂指针
    std::size_t joint_count_{0};                ///< 关节数量
    std::vector<float> start_joint_pos_;        ///< 起始关节位置
    std::vector<float> reset_joint_pos_;        ///< 目标复位位置
    std::vector<float> default_kp_;             ///< 默认位置增益
    std::vector<float> default_kd_;             ///< 默认速度增益
    std::vector<double> reset_joint_pos_param_; ///< 复位位置参数原始值
    std::vector<double> default_kp_param_;      ///< 位置增益参数原始值
    std::vector<double> default_kd_param_;      ///< 速度增益参数原始值
    rclcpp::Time reset_start_time_;             ///< 复位开始时间
    float reset_duration_{3.0f};                ///< 复位时长（秒）
    float reset_tolerance_{0.01f};              ///< 到位容差（弧度）
    float reset_settle_{2.0f};                  ///< 复位时长结束后的宽限时长（秒）
    float progress_{0.0f};                      ///< 复位进度 [0, 1]
    bool reset_done_{false};                    ///< 复位完成标志
    bool give_up_warned_{false};                ///< 是否已就「超时仍未到位」告警（只告警一次）

    /// 重力补偿（docs/bugs.md O6）。buffer 在构造阶段分配，run() 中不再分配内存。
    HoldGravityFeedforward gravity_;
};
