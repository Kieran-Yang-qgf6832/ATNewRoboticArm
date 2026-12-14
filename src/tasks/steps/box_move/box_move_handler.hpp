/**
 * @file box_move_handler.hpp
 * @brief box_move 步骤：读取视觉目标面并执行位置约束运动
 */

#pragma once

#include "context/task_context.hpp"
#include "steps/common/box_motion.hpp"
#include "task_manager/task_config.hpp"
#include "task_manager/step_handler.hpp"

class BoxMoveHandler : public StepHandler {
public:
    BoxMoveHandler(BoxMotion& motion, const TaskConfig& config, TaskContext& context);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    BoxMotion& motion_;
    const TaskConfig& config_;
    TaskContext& context_;
};