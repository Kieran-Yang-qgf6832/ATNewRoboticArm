#include "steps/common/timed_state_motion.hpp"

#include <string>

#include <rclcpp/logging.hpp>

TimedStateMotion::TimedStateMotion(StateWaiter& states, ITaskClock& clock, rclcpp::Logger logger)
    : states_(states)
    , clock_(clock)
    , logger_(logger) {}

StepResult TimedStateMotion::run_timed_state(const Step& step, const std::string& state_name) {
    const StepResult entered = states_.switch_and_wait(state_name);
    if (!entered.ok) {
        return entered;
    }

    RCLCPP_INFO(logger_, "%s active for %.2f s", state_name.c_str(), step.duration);
    clock_.sleep_with_spin(step.duration);

    if (!states_.set_state("idel").ok) {
        return StepResult::failure("failed to switch arm_controller back to idel after " + state_name);
    }
    clock_.sleep_with_spin(states_.state_settle());
    return states_.wait_for_idel(state_name);
}