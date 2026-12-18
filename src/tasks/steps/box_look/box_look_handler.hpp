/**
 * @file box_look_handler.hpp
 * @brief box_look 步骤：读取一帧视觉目标并缓存，不产生运动
 *
 * 用于“搬运前先锁定放置目标”：把 target_face 的顶面位姿写入 BoxTargetStore，
 * 后续 box_move 用 use_cached_snapshot: true 复用，避免搬运中的块进入视野后
 * 抢占目标选择。
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>

#include "context/task_context.hpp"
#include "modules/box_target.hpp"
#include "task_manager/task_config.hpp"
#include "task_manager/step_handler.hpp"

class BoxLookHandler : public StepHandler {
public:
    BoxLookHandler(BoxTargetResolver& target_resolver, BoxTargetStore& target_store, const TaskConfig& config,
                   TaskContext& context, rclcpp::Logger logger);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    BoxTargetResolver& target_resolver_;
    BoxTargetStore& target_store_;
    const TaskConfig& config_;
    TaskContext& context_;
    rclcpp::Logger logger_;
};