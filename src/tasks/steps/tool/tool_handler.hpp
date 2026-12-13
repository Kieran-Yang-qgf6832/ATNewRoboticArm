/**
 * @file tool_handler.hpp
 * @brief tool 步骤：末端执行器开关量
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>

#include "task_manager/task_config.hpp"
#include "task_manager/step_fields.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

class ToolHandler : public StepHandler {
public:
    ToolHandler(IToolSink& sink, const ToolConfig& config, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    bool action_is_on(const std::string& action) const;
    bool action_is_off(const std::string& action) const;

    IToolSink& sink_;
    const ToolConfig& config_;
    rclcpp::Logger logger_;
};