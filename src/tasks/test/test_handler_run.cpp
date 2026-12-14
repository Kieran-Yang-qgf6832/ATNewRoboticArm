#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "context/task_blackboard_keys.hpp"
#include "steps/common/joint_console_motion.hpp"

#include "harness.hpp"

TEST(HandlerRun, JointMovePublishesAndVerifies) {
    Harness harness;
    harness.trajectory.joint_feedback = &harness.controller.positions;

    Step step = make_step("joint_move");
    step.duration = 1.0;
    step.target   = {0.2, 0.0, 0.0, 0.0, 0.0};
    step.tolerance = 0.01;

    const StepResult result = harness.joint_move.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    ASSERT_EQ(harness.trajectory.joint_points.size(), 2U);
    EXPECT_FLOAT_EQ(harness.trajectory.joint_points.back()[0], 0.2F);
    ASSERT_FALSE(harness.controller.requested_states.empty());
    EXPECT_EQ(harness.controller.requested_states.back(), "joint_traj");
}

TEST(HandlerRun, JointMoveReportsIgnoredTrajectory) {
    Harness harness;
    harness.controller.positions = {0.0, 0.0, 0.0, 0.0, 0.0};

    Step step = make_step("joint_move");
    step.duration  = 1.0;
    step.target    = {0.5, 0.0, 0.0, 0.0, 0.0};
    step.tolerance = 0.01;

    const StepResult result = harness.joint_move.run(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("ignored"), std::string::npos);
}

TEST(HandlerRun, CartMoveAppliesOffset) {
    Harness harness;
    const std::vector<double> start{0.1, 0.2, 0.3, 0.0, 0.0, 0.0};
    const std::vector<double> target{0.1, 0.2, 0.25, 0.0, 0.0, 0.0};
    harness.frames.pose_queue.push_back(start);
    harness.frames.pose_queue.push_back(target);

    Step step = make_step("cart_move");
    step.duration  = 1.0;
    step.offset    = {0.0, 0.0, -0.05};
    step.tolerance = 0.005;

    const StepResult result = harness.cart_move.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    ASSERT_EQ(harness.trajectory.cart_points.size(), 2U);
    EXPECT_FLOAT_EQ(harness.trajectory.cart_points.back()[2], 0.25F);
}

TEST(HandlerRun, CartMoveReportsIgnoredTrajectory) {
    Harness harness;
    const std::vector<double> start{0.1, 0.2, 0.3, 0.0, 0.0, 0.0};
    harness.frames.pose_queue.push_back(start);
    harness.frames.pose_queue.push_back(start);

    Step step = make_step("cart_move");
    step.duration  = 1.0;
    step.offset    = {0.0, 0.0, -0.05};
    step.tolerance = 0.005;

    const StepResult result = harness.cart_move.run(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("ignored"), std::string::npos);
}

TEST(HandlerRun, ToolPublishesSwitchState) {
    Harness harness;
    Step step = make_step("tool");
    step.action = "suck";

    const StepResult result = harness.tool_handler.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_TRUE(harness.tool_sink.published);
    EXPECT_TRUE(harness.tool_sink.last_on);
}

TEST(HandlerRun, TeachAndMeasureReturnToIdel) {
    Harness harness;

    Step teach = make_step("teach");
    teach.duration = 1.0;
    const StepResult teach_result = harness.teach.run(teach);
    EXPECT_TRUE(teach_result.ok) << teach_result.message;
    ASSERT_GE(harness.controller.requested_states.size(), 2U);
    EXPECT_EQ(harness.controller.requested_states.front(), "teach_pendant");
    EXPECT_EQ(harness.controller.requested_states.back(), "idel");

    Step measure = make_step("measure");
    measure.duration = 1.0;
    const StepResult measure_result = harness.measure.run(measure);
    EXPECT_TRUE(measure_result.ok) << measure_result.message;
    EXPECT_EQ(harness.controller.requested_states.back(), "idel");
}

TEST(HandlerRun, ResetWaitsForIdel) {
    Harness harness;
    harness.controller.auto_idle_on_reset = true;

    Step step = make_step("reset");
    const StepResult result = harness.reset.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    ASSERT_FALSE(harness.controller.requested_states.empty());
    EXPECT_EQ(harness.controller.requested_states.front(), "reset");
}

TEST(HandlerRun, WaitAndIdelUseClock) {
    Harness harness;

    Step wait = make_step("wait");
    wait.duration = 2.0;
    const StepResult wait_result = harness.wait.run(wait);
    EXPECT_TRUE(wait_result.ok);
    EXPECT_DOUBLE_EQ(harness.clock.total_sleep_, 2.0);

    const double before = harness.clock.total_sleep_;
    Step idel           = make_step("idel");
    const StepResult idel_result = harness.idel.run(idel);
    EXPECT_TRUE(idel_result.ok) << idel_result.message;
    EXPECT_NEAR(harness.clock.total_sleep_ - before, 0.2, 1e-9);
}

TEST(HandlerRun, JointConsoleAcceptsScriptedInput) {
    TaskConfig config = make_config();
    JointConsoleConfig console_config;
    console_config.joint_names      = {"joint1", "joint2", "joint3", "joint4", "joint5"};
    console_config.joint_min.assign(5, -2.0);
    console_config.joint_max.assign(5, 2.0);
    console_config.max_step_rad     = 0.5;
    console_config.default_duration = 3.0;
    console_config.state_settle     = 0.1;
    console_config.settle_duration  = 0.1;

    FakeClock clock;
    FakeController controller;
    FakeTrajectory trajectory;
    StateWaiter states(controller, clock, StateWaiterConfig{1.0, 0.1});
    JointConsoleMotion motion(controller, controller, trajectory, states, clock, console_config,
                              rclcpp::get_logger("tasks_test"));
    FakeConsoleInput input;
    input.lines = {"0", "0", "0", "0", "0", "1", "exit"};

    Step step = make_step("joint_console");
    step.tolerance = 0.01;

    const StepResult result = motion.run(step, input);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_TRUE(trajectory.joint_published);
    EXPECT_TRUE(input.ended);
}

TEST(HandlerRun, BoxPregraspAcquiresTargetAndMoves) {
    Harness harness;
    harness.targets.target.valid          = true;
    harness.targets.target.child_frame_id = "target_face";
    harness.targets.target.header.stamp   = harness.ros_clock->now();
    harness.frames.lookup_pose            = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    harness.frames.lookup_quaternion      = {0.0, 0.0, 0.0, 1.0};
    harness.frames.pose                   = {0.1, 0.2, 0.3, 0.0, 0.0, 0.0};
    harness.frames.quaternion             = {0.0, 0.0, 0.0, 1.0};
    harness.ik_client.predicate           = [](const IkRequest&) { return true; };

    Step step = make_step("box_pregrasp");
    step.frame       = "target_face";
    step.tool_offset = 0.039;
    step.duration    = 0.1;
    step.tolerance   = 0.01;

    std::string error;
    ASSERT_TRUE(harness.box_pregrasp.validate(&step, &error)) << error;
    const StepResult result = harness.box_pregrasp.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_EQ(harness.ik_client.requests.size(), 1U);
    EXPECT_EQ(harness.ik_client.requests.front().mode,
              robot_msgs::srv::SolveIK::Request::MODE_POSITION_TOOL_AXIS);
    EXPECT_TRUE(harness.trajectory.joint_published);

    BoxTargetSnapshot stored;
    ASSERT_TRUE(harness.target_store.peek(&stored));
    EXPECT_TRUE(stored.valid);
}

TEST(HandlerRun, BoxMoveTimesOutWithoutTarget) {
    Harness harness;
    harness.targets.have = false;

    Step step = make_step("box_move");
    step.duration    = 1.0;
    step.frame       = harness.config.box_move.frame;
    step.tool_offset = harness.config.box_move.tool_offset;
    step.tolerance   = 0.05;

    const StepResult result = harness.box_move.run(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("no valid target"), std::string::npos);
}
TEST(HandlerRun, BoxMoveUsesCachedSnapshot) {
    Harness harness;
    BoxTargetSnapshot snapshot;
    snapshot.valid          = true;
    snapshot.frame          = "target_face";
    snapshot.face_position  = {0.4, 0.0, 0.2, 0.0, 0.0, 0.0};
    snapshot.face_quaternion = {0.0, 0.0, 0.0, 1.0};
    snapshot.stamp          = harness.ros_clock->now();
    harness.target_store.store(snapshot);
    harness.context.set_string(task_blackboard_keys::kHandoverTargetFrame, "target_face");
    harness.frames.pose_queue.push_back({0.1, 0.2, 0.3, 0.0, 0.0, 0.0});
    harness.frames.pose_queue.push_back({0.4, 0.0, 0.161, 0.0, 0.0, 0.0});

    Step step = make_step("box_move");
    step.duration            = 1.0;
    step.frame               = "auto";
    step.use_cached_snapshot = true;
    step.tool_offset         = harness.config.box_move.tool_offset;
    step.tolerance           = 0.05;

    std::string error;
    ASSERT_TRUE(harness.box_move.validate(&step, &error)) << error;
    const StepResult result = harness.box_move.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    EXPECT_TRUE(harness.trajectory.cart_published);
}