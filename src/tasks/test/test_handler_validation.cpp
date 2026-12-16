#include <gtest/gtest.h>

#include <memory>
#include <string>
#include <vector>

#include "steps/common/joint_console_motion.hpp"
#include "steps/joint_console/joint_console_handler.hpp"

#include "harness.hpp"



TEST(HandlerValidation, JointMoveDefaultsAndShape) {
    Harness harness;
    Step step = make_step("joint_move");
    step.duration = 1.0;
    step.target   = {0.0, 1.2, 2.0, -1.0, 0.0};

    std::string error;
    ASSERT_TRUE(harness.joint_move.validate(&step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.01);

    Step wrong_size = make_step("joint_move");
    wrong_size.duration = 1.0;
    wrong_size.target   = {1.0, 2.0};
    EXPECT_FALSE(harness.joint_move.validate(&wrong_size, &error));
    EXPECT_NE(error.find("needs 5 joint values"), std::string::npos);

    Step extra = make_step("joint_move");
    extra.duration = 1.0;
    extra.target   = {0.0, 1.2, 2.0, -1.0, 0.0};
    extra.offset   = {0.0, 0.0, 0.0};
    EXPECT_FALSE(harness.joint_move.validate(&extra, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos);
}

TEST(HandlerValidation, JointWaypointsShapeAndCount) {
    Harness harness;
    Step step = make_step("joint_waypoints");
    step.waypoints = {{0, 0, 0, 0, 0}};

    std::string error;
    ASSERT_TRUE(harness.joint_waypoints.validate(&step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.01);

    Step empty = make_step("joint_waypoints");
    EXPECT_FALSE(harness.joint_waypoints.validate(&empty, &error));
    EXPECT_NE(error.find("non-empty"), std::string::npos);

    Step too_many = make_step("joint_waypoints");
    too_many.waypoints.assign(9, {0, 0, 0, 0, 0});
    EXPECT_FALSE(harness.joint_waypoints.validate(&too_many, &error));
    EXPECT_NE(error.find("1..8 waypoints"), std::string::npos);

    Step bad_point = make_step("joint_waypoints");
    bad_point.waypoints = {{0, 0, 0}};
    EXPECT_FALSE(harness.joint_waypoints.validate(&bad_point, &error));
    EXPECT_NE(error.find("needs 5 joint values"), std::string::npos);

    Step extra = make_step("joint_waypoints");
    extra.waypoints = {{0, 0, 0, 0, 0}};
    extra.to        = "ready";
    EXPECT_FALSE(harness.joint_waypoints.validate(&extra, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos);
}

TEST(HandlerValidation, PosMoveDefaultsAndOrientationRules) {
    Harness harness;
    Step step = make_step("pos_move");
    step.duration = 1.0;
    step.position = {0.4, 0.0, 0.2};

    std::string error;
    ASSERT_TRUE(harness.pos_move.validate(&step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.005);
    EXPECT_DOUBLE_EQ(step.max_drift_deg, harness.config.max_drift_deg);

    Step both = make_step("pos_move");
    both.duration = 1.0;
    both.to       = "pick";
    both.position = {0.1, 0.2, 0.3};
    EXPECT_FALSE(harness.pos_move.validate(&both, &error));
    EXPECT_NE(error.find("either 'to' or 'position'"), std::string::npos);

    Step oriented = make_step("pos_move");
    oriented.duration    = 1.0;
    oriented.position    = {0.1, 0.2, 0.3};
    oriented.orientation = {0.0, 0.0, 0.0, 2.0};
    ASSERT_TRUE(harness.pos_move.validate(&oriented, &error)) << error;
    EXPECT_DOUBLE_EQ(oriented.orientation[3], 1.0);

    Step drift_with_orientation = make_step("pos_move");
    drift_with_orientation.duration    = 1.0;
    drift_with_orientation.position    = {0.1, 0.2, 0.3};
    drift_with_orientation.orientation = {0.0, 0.0, 0.0, 1.0};
    drift_with_orientation.max_drift_deg = 5.0;
    EXPECT_FALSE(harness.pos_move.validate(&drift_with_orientation, &error));
    EXPECT_NE(error.find("does not use 'max_drift_deg'"), std::string::npos);
}

TEST(HandlerValidation, BoxMoveFillsGlobalDefaults) {
    Harness harness;
    Step step = make_step("box_move");
    step.duration = 1.0;

    std::string error;
    ASSERT_TRUE(harness.box_move.validate(&step, &error)) << error;
    EXPECT_EQ(step.frame, harness.config.box_move.frame);
    EXPECT_DOUBLE_EQ(step.tool_offset, harness.config.box_move.tool_offset);
    EXPECT_DOUBLE_EQ(step.tolerance, 0.05);

    Step explicit_values = make_step("box_move");
    explicit_values.duration = 1.0;
    explicit_values.frame    = "box_top";
    explicit_values.has_tool_offset = true;
    explicit_values.tool_offset     = 0.05;
    ASSERT_TRUE(harness.box_move.validate(&explicit_values, &error)) << error;
    EXPECT_EQ(explicit_values.frame, "box_top");
    EXPECT_DOUBLE_EQ(explicit_values.tool_offset, 0.05);

    Step bad_offset = make_step("box_move");
    bad_offset.duration = 1.0;
    bad_offset.offset   = {0.0, 0.0};
    EXPECT_FALSE(harness.box_move.validate(&bad_offset, &error));
    EXPECT_NE(error.find("3-element 'offset'"), std::string::npos);

    Step bad_tool_offset = make_step("box_move");
    bad_tool_offset.duration        = 1.0;
    bad_tool_offset.has_tool_offset = true;
    bad_tool_offset.tool_offset     = -0.1;
    EXPECT_FALSE(harness.box_move.validate(&bad_tool_offset, &error));
    EXPECT_NE(error.find("non-negative"), std::string::npos);

    Step oriented = make_step("box_move");
    oriented.duration    = 1.0;
    oriented.orientation = {0, 0, 0, 2};
    ASSERT_TRUE(harness.box_move.validate(&oriented, &error)) << error;
    EXPECT_DOUBLE_EQ(oriented.orientation[3], 1.0);

    Step bad_orientation_size = make_step("box_move");
    bad_orientation_size.duration    = 1.0;
    bad_orientation_size.orientation = {0, 0, 1};
    EXPECT_FALSE(harness.box_move.validate(&bad_orientation_size, &error));
    EXPECT_NE(error.find("4-element 'orientation'"), std::string::npos);

    Step degenerate_orientation = make_step("box_move");
    degenerate_orientation.duration    = 1.0;
    degenerate_orientation.orientation = {0, 0, 0, 0};
    EXPECT_FALSE(harness.box_move.validate(&degenerate_orientation, &error));
    EXPECT_NE(error.find("degenerate"), std::string::npos);
}

TEST(HandlerValidation, BoxLookFillsDefaultFrame) {
    Harness harness;
    Step step = make_step("box_look");

    std::string error;
    ASSERT_TRUE(harness.box_look.validate(&step, &error)) << error;
    EXPECT_EQ(step.frame, harness.config.box_move.frame);

    Step explicit_frame = make_step("box_look");
    explicit_frame.frame = "target_face_big";
    ASSERT_TRUE(harness.box_look.validate(&explicit_frame, &error)) << error;
    EXPECT_EQ(explicit_frame.frame, "target_face_big");

    Step bad = make_step("box_look");
    bad.offset = {0.0, 0.0, 0.0};
    EXPECT_FALSE(harness.box_look.validate(&bad, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos);
}

TEST(HandlerValidation, TaskSpaceMoveOffsetAndTolerance) {
    Harness harness;
    Step step = make_step("cart_move");
    step.duration = 1.0;
    step.offset   = {0.0, 0.0, -0.05};

    std::string error;
    ASSERT_TRUE(harness.cart_move.validate(&step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.005);

    Step admittance = make_step("admittance_move");
    admittance.duration = 1.0;
    admittance.offset   = {0.0, 0.0, -0.05};
    ASSERT_TRUE(harness.admittance_move.validate(&admittance, &error)) << error;
    EXPECT_DOUBLE_EQ(admittance.tolerance, 0.005);

    Step missing = make_step("cart_move");
    missing.duration = 1.0;
    EXPECT_FALSE(harness.cart_move.validate(&missing, &error));
    EXPECT_NE(error.find("requires an 'offset'"), std::string::npos);

    Step wrong_size = make_step("cart_move");
    wrong_size.duration = 1.0;
    wrong_size.offset   = {0.0, 1.0};
    EXPECT_FALSE(harness.cart_move.validate(&wrong_size, &error));
    EXPECT_NE(error.find("3-element 'offset'"), std::string::npos);
}

TEST(HandlerValidation, CartWaypointsShapeAndQuaternion) {
    Harness harness;
    Step step = make_step("cart_waypoints");
    step.waypoints = {{0, 0, 0, 0, 0, 0, 1}};

    std::string error;
    ASSERT_TRUE(harness.cart_waypoints.validate(&step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.005);

    Step degenerate = make_step("cart_waypoints");
    degenerate.waypoints = {{0, 0, 0, 0, 0, 0, 0}};
    EXPECT_FALSE(harness.cart_waypoints.validate(&degenerate, &error));
    EXPECT_NE(error.find("degenerate quaternion"), std::string::npos);

    Step wrong_size = make_step("cart_waypoints");
    wrong_size.waypoints = {{0, 0, 0, 0, 0, 0}};
    EXPECT_FALSE(harness.cart_waypoints.validate(&wrong_size, &error));
    EXPECT_NE(error.find("needs 7 values"), std::string::npos);
}

TEST(HandlerValidation, ToolAndTimedStateHandlers) {
    Harness harness;
    std::string error;

    Step tool_on = make_step("tool");
    tool_on.action = "suck";
    EXPECT_TRUE(harness.tool_handler.validate(&tool_on, &error)) << error;

    Step tool_alias = make_step("tool");
    tool_alias.action = "on";
    EXPECT_TRUE(harness.tool_handler.validate(&tool_alias, &error)) << error;

    Step tool_off = make_step("tool");
    tool_off.action = "release";
    EXPECT_TRUE(harness.tool_handler.validate(&tool_off, &error)) << error;

    Step tool_bad = make_step("tool");
    tool_bad.action = "invalid";
    EXPECT_FALSE(harness.tool_handler.validate(&tool_bad, &error));
    EXPECT_NE(error.find("neither"), std::string::npos);

    Step with_extra = make_step("reset");
    with_extra.to   = "ready";
    EXPECT_FALSE(harness.reset.validate(&with_extra, &error));
    EXPECT_NE(error.find("reset accepts no fields"), std::string::npos);

    Step teach_extra = make_step("teach");
    teach_extra.offset = {0, 0, 0};
    EXPECT_FALSE(harness.teach.validate(&teach_extra, &error));
    EXPECT_NE(error.find("teach accepts no fields"), std::string::npos);

    Step measure_extra = make_step("measure");
    measure_extra.action = "suck";
    EXPECT_FALSE(harness.measure.validate(&measure_extra, &error));
    EXPECT_NE(error.find("measure accepts no fields"), std::string::npos);
}

TEST(HandlerValidation, WaitAndIdelRejectExtraFields) {
    Harness harness;
    std::string error;

    Step wait = make_step("wait");
    wait.duration = 1.0;
    EXPECT_TRUE(harness.wait.validate(&wait, &error)) << error;

    wait.to = "ready";
    EXPECT_FALSE(harness.wait.validate(&wait, &error));
    EXPECT_NE(error.find("wait accepts no fields"), std::string::npos);

    Step idel = make_step("idel");
    EXPECT_TRUE(harness.idel.validate(&idel, &error)) << error;

    idel.offset = {0, 0, 0};
    EXPECT_FALSE(harness.idel.validate(&idel, &error));
    EXPECT_NE(error.find("idel accepts no fields"), std::string::npos);
}

TEST(HandlerValidation, BoxPregraspDefaultsAndFieldRules) {
    Harness harness;
    Step step = make_step("box_pregrasp");

    std::string error;
    ASSERT_TRUE(harness.box_pregrasp.validate(&step, &error)) << error;
    EXPECT_EQ(step.frame, harness.config.box_move.frame);
    EXPECT_DOUBLE_EQ(step.tool_offset, harness.config.box_move.tool_offset);
    EXPECT_DOUBLE_EQ(step.duration, 4.0);
    EXPECT_DOUBLE_EQ(step.tolerance, 0.02);

    Step bad_offset = make_step("box_pregrasp");
    bad_offset.offset = {0.0, 0.0};
    EXPECT_FALSE(harness.box_pregrasp.validate(&bad_offset, &error));
    EXPECT_NE(error.find("3-element 'offset'"), std::string::npos);

    Step non_box_field = make_step("box_pregrasp");
    non_box_field.orientation = {0.0, 0.0, 0.0, 1.0};
    EXPECT_FALSE(harness.box_pregrasp.validate(&non_box_field, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos);

    Step negative = make_step("box_pregrasp");
    negative.pregrasp_distance = -0.1;
    EXPECT_FALSE(harness.box_pregrasp.validate(&negative, &error));
    EXPECT_NE(error.find("non-negative"), std::string::npos);
}

TEST(HandlerValidation, JointConsoleDurationAndFields) {

    JointConsoleConfig console_config;
    console_config.joint_names      = {"joint1", "joint2", "joint3", "joint4", "joint5"};
    console_config.joint_min.assign(5, -2.0);
    console_config.joint_max.assign(5, 2.0);
    console_config.max_step_rad     = 0.5;
    console_config.default_duration = 3.0;

    FakeClock clock;
    FakeController controller;
    FakeTrajectory trajectory;
    StateWaiter states(controller, clock, StateWaiterConfig{1.0, 0.1});
    JointConsoleMotion motion(controller, controller, trajectory, states, clock, console_config,
                              rclcpp::get_logger("tasks_test"));
    FakeConsoleInputFactory input_factory;
    JointConsoleHandler handler(motion, input_factory, [] {});

    std::string error;
    Step step = make_step("joint_console");
    step.duration = 0.0;
    EXPECT_TRUE(handler.validate(&step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.01);

    step.duration = -1.0;
    EXPECT_FALSE(handler.validate(&step, &error));
    EXPECT_NE(error.find("non-negative"), std::string::npos);

    Step with_extra = make_step("joint_console");
    with_extra.to   = "ready";
    EXPECT_FALSE(handler.validate(&with_extra, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos);
}