/**
 * @file cart_waypoints_handler.hpp
 * @brief cart_waypoints 步骤
 */

#pragma once

#include "steps/common/cart_motion.hpp"
#include "task_manager/step_handler.hpp"

class CartWaypointsHandler : public StepHandler {
public:
    explicit CartWaypointsHandler(CartMotion& motion);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    CartMotion& motion_;
};