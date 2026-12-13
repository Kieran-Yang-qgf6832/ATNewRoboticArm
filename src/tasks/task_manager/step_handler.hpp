/**
 * @file step_handler.hpp
 * @brief 单类步骤组件的统一接口
 *
 * 每个步骤类型对应一个 StepHandler：静态属性由 descriptor() 自描述，
 * 配置语义校验由 validate() 完成，执行由 run() 完成。
 *
 * handler 只返回 StepResult，不直接控制控制器状态机；失败回退与日志由
 * TaskManager 统一处理，保证所有步骤的失败语义一致。
 */

#pragma once

#include <string>
#include <utility>

#include "task_manager/step_types.hpp"

/**
 * @brief 单步执行结果
 *
 * 成功时 message 为空；失败时 message 是给调用方打印的原因。
 */
struct StepResult {
    bool ok{true};
    std::string message;

    static StepResult success() { return {}; }

    static StepResult failure(std::string message) { return {false, std::move(message)}; }
};

/**

 * @brief 单类步骤组件接口
 */
class StepHandler {
public:
    virtual ~StepHandler() = default;

    /// @return 本步骤类型的静态属性
    virtual const StepDescriptor& descriptor() const = 0;

    /**
     * @brief 语义校验
     *
     * 允许就地补全字段默认值，与迁移前 TaskManager::validate_step 的行为一致。
     *
     * @param step  输入输出：待校验步骤
     * @param error 输出：失败原因
     * @return true 校验通过
     */
    virtual bool validate(Step* step, std::string* error) const = 0;

    /**
     * @brief 执行步骤
     * @param step 已通过 validate 的步骤
     * @return 成功/失败与失败原因
     */
    virtual StepResult run(const Step& step) = 0;
};