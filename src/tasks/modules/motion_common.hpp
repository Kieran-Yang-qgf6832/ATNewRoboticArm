/**
 * @file motion_common.hpp
 * @brief 运动组件共享的等待、参考系换算与判据工具
 */

#pragma once

#include <string>
#include <vector>

#include "steps/common/clock.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

/// 定长小数格式化（仅用于日志与提示）
std::string format_number(double value, int precision);

/// 把字符串列表拼成便于日志阅读的形式
std::string join_strings(const std::vector<std::string>& values);

/// 把关节角/位姿转成轨迹消息需要的 float 向量
std::vector<float> to_float(const std::vector<double>& values);

/**
 * @brief 判定一次运动是否「实际执行了」
 * @param residual   末态残差
 * @param commanded  指令位移
 * @param moved      实际位移
 * @param tolerance  到位容差
 * @param off_target 输出：是否为「到位但超容差」
 * @return true 看起来正常执行了
 */
bool motion_looks_executed(double residual, double commanded, double moved, double tolerance, bool* off_target);

/// 控制器状态等待配置
struct StateWaiterConfig {
    double step_timeout{30.0};
    double state_settle{0.6};
};

/**
 * @brief 控制器状态切换与等待
 *
 * 封装「切状态 -> 等待稳定 -> 轮询 current_state」的模板，所有运动组件共用。
 */
class StateWaiter {
public:
    StateWaiter(IControllerStateClient& state, ITaskClock& clock, StateWaiterConfig config);

    /// 切换状态并等待控制器实际进入
    StepResult switch_and_wait(const std::string& state);

    /// 等待控制器进入 expected；若提前回退 idel 立即失败
    StepResult wait_for_state(const std::string& expected);

    /// 等待控制器回到 idel
    StepResult wait_for_idel(const std::string& context);

    /// 只发状态切换请求，不等待
    StepResult set_state(const std::string& state);

    /// 等待指定时长（同时驱动 ROS 回调）
    void hold(double seconds);

    /// 读取控制器当前实际状态（空字符串表示未知）
    std::string current_state(double timeout_sec = 2.0) const { return state_.controller_state(timeout_sec); }

    double state_settle() const { return config_.state_settle; }

private:
    IControllerStateClient& state_;
    ITaskClock& clock_;
    StateWaiterConfig config_;
};

/**
 * @brief 笛卡尔验收参考系统一
 *
 * 补偿开启时把起点/目标换算到 world，实测也从 world 取；补偿未生效时
 * 保持基座系口径。
 */
class CartesianReference {
public:
    CartesianReference(IFrameProvider& frames, std::string world_frame);

    bool resolve(std::vector<double>* start, std::vector<double>* target, std::vector<double>* actual) const;

private:
    IFrameProvider& frames_;
    std::string world_frame_;
};