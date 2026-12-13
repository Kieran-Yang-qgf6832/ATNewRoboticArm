#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

#include "task_manager/step_registry.hpp"
#include "steps/idel/idel_handler.hpp"
#include "steps/wait/wait_handler.hpp"

namespace {

class FakeClock : public ITaskClock {
public:
    bool ros_ok() const override { return true; }

    double monotonic_seconds() const override { return now_; }

    void sleep_with_spin(double seconds) override {
        now_ += seconds;
        total_sleep_ += seconds;
    }

    double now_{0.0};
    double total_sleep_{0.0};
};

class FakeControllerStateClient : public IControllerStateClient {
public:
    bool wait_for_service(double) const override { return true; }

    bool set_exp_state(const std::string& state_name, double) override {
        requested_ = state_name;
        return set_result_;
    }

    std::string controller_state(double) const override { return state_; }

    bool require_controller_idel(const std::string&, double) const override { return true; }

    void spin_some() override {}

    std::string requested_;
    std::string state_{"idel"};
    bool set_result_{true};
};

class FakeHandler : public StepHandler {
public:
    explicit FakeHandler(std::string type)
        : descriptor_{true, std::move(type), false, false, nullptr, 0.0, {}} {}

    const StepDescriptor& descriptor() const override { return descriptor_; }

    bool validate(Step*, std::string*) const override { return true; }

    StepResult run(const Step&) override { return StepResult::success(); }

private:
    StepDescriptor descriptor_;
};

} // namespace

TEST(StepRegistry, RegistersAndFindsHandler) {
    StepRegistry registry;
    std::string error;
    ASSERT_TRUE(registry.add(std::make_unique<FakeHandler>("fake"), &error));
    EXPECT_TRUE(registry.contains("fake"));
    EXPECT_NE(registry.find("fake"), nullptr);
    EXPECT_EQ(registry.descriptor("fake").type, "fake");
    EXPECT_TRUE(registry.descriptor("fake").known);
    EXPECT_EQ(registry.known_types(), std::vector<std::string>{"fake"});
}

TEST(StepRegistry, RejectsDuplicateType) {
    StepRegistry registry;
    std::string error;
    ASSERT_TRUE(registry.add(std::make_unique<FakeHandler>("fake"), &error));
    EXPECT_FALSE(registry.add(std::make_unique<FakeHandler>("fake"), &error));
    EXPECT_NE(error.find("duplicate"), std::string::npos);
}

TEST(StepRegistry, UnknownTypeReportsNotKnown) {
    StepRegistry registry;
    EXPECT_FALSE(registry.contains("missing"));
    EXPECT_EQ(registry.find("missing"), nullptr);
    EXPECT_FALSE(registry.descriptor("missing").known);
}

TEST(WaitHandler, RejectsExtraFields) {
    FakeClock clock;
    WaitHandler handler(clock);
    Step step;
    step.type = "wait";
    step.duration = 1.0;
    step.to = "unexpected";

    std::string error;
    EXPECT_FALSE(handler.validate(&step, &error));
    EXPECT_NE(error.find("wait accepts no fields"), std::string::npos);
}

TEST(WaitHandler, RunSleepsDuration) {
    FakeClock clock;
    WaitHandler handler(clock);
    Step step;
    step.type = "wait";
    step.duration = 2.5;

    const StepResult result = handler.run(step);
    EXPECT_TRUE(result.ok);
    EXPECT_DOUBLE_EQ(clock.total_sleep_, 2.5);
}

TEST(IdelHandler, RunSwitchesToIdelAndHolds) {
    FakeClock clock;
    FakeControllerStateClient state;
    IdelHandler handler(state, clock, IdelHandlerConfig{0.6, 0.3, 1.0});
    Step step;
    step.type = "idel";

    const StepResult result = handler.run(step);
    EXPECT_TRUE(result.ok);
    EXPECT_EQ(state.requested_, "idel");
    EXPECT_NEAR(clock.total_sleep_, 0.9, 1e-9);
}

TEST(IdelHandler, ReportsTimeoutWhenStateNeverIdel) {
    FakeClock clock;
    FakeControllerStateClient state;
    state.state_ = "joint_traj";
    IdelHandler handler(state, clock, IdelHandlerConfig{0.6, 0.3, 0.1});
    Step step;
    step.type = "idel";

    const StepResult result = handler.run(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("did not reach 'idel'"), std::string::npos);
}