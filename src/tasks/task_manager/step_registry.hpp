/**
 * @file step_registry.hpp
 * @brief 步骤 handler 注册与查询
 *
 * 注册表是任务层唯一的步骤词汇表来源：parse_step 的未知类型检查、
 * 序列执行的步骤分派都通过它查询，不再维护中心静态表。
 */

#pragma once

#include <map>
#include <memory>
#include <string>
#include <vector>

#include "task_manager/step_handler.hpp"

/**
 * @brief 步骤 handler 注册表
 *
 * 生命周期内只注册不注销；重复注册同一类型会被拒绝。
 */
class StepRegistry {
public:
    /**
     * @brief 注册一个步骤 handler
     * @param handler handler 实例；注册表接管所有权
     * @param error   输出：失败原因
     * @return true 注册成功
     */
    bool add(std::unique_ptr<StepHandler> handler, std::string* error);

    /**
     * @brief 查询步骤 handler
     * @param type 步骤类型名
     * @return handler 指针；未注册时返回 nullptr
     */
    StepHandler* find(const std::string& type);

    /// @copydoc find(const std::string&)
    const StepHandler* find(const std::string& type) const;

    /// @return 类型是否已注册
    bool contains(const std::string& type) const;

    /**
     * @brief 查询步骤类型属性
     * @param type 步骤类型名
     * @return 属性副本；未注册时 known=false
     */
    StepDescriptor descriptor(const std::string& type) const;

    /// @return 全部已注册类型名（按字典序）
    std::vector<std::string> known_types() const;

private:
    std::map<std::string, std::unique_ptr<StepHandler>> handlers_;
};