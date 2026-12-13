/**
 * @file pos_move_handler.hpp
 * @brief pos_move 步骤：位置约束的绝对目标轨迹
 */

#pragma once

#include "task_manager/task_config.hpp"
#include "steps/common/position_motion.hpp"
#include "task_manager/step_handler.hpp"

class PosMoveHandler : public StepHandler {
public:
    PosMoveHandler(PositionMotion& motion, const TaskConfig& config);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    PositionMotion& motion_;
    const TaskConfig& config_;
};