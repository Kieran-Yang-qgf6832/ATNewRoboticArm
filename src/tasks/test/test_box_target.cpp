#include <gtest/gtest.h>

#include <memory>
#include <vector>

#include <rclcpp/clock.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "steps/common/box_motion.hpp"
#include "modules/box_target.hpp"
#include "modules/motion_math.hpp"

#include "fakes.hpp"
#include "harness.hpp"

TEST(BoxTarget, ResolvesGoalAndPreferredGeometry) {
    FakeClock clock;
    FakeFrames frames;
    FakeTargetFaces targets;
    auto ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

    frames.lookup_pose       = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    frames.lookup_quaternion = {0.0, 0.0, 0.0, 1.0};
    targets.target.valid           = true;
    targets.target.child_frame_id  = "target_face";
    targets.target.header.stamp    = ros_clock->now();

    BoxTargetResolver resolver(
        targets, frames, clock, ros_clock, rclcpp::get_logger("tasks_test"),
        BoxTargetConfig{5.0, 1.0, false});

    BoxTargetSnapshot snapshot;
    std::string error;
    ASSERT_TRUE(resolver.acquire("target_face", &snapshot, &error)) << error;
    ASSERT_EQ(snapshot.face_position.size(), 6U);

    BoxGoal goal;
    ASSERT_TRUE(resolver.resolve_goal(snapshot, 0.039, {}, false, robot_msgs::tool_axis::ToolAxis::MinusZ, &goal,
                                      &error))
        << error;
    ASSERT_EQ(goal.position.size(), 3U);
    EXPECT_NEAR(goal.position[0], 0.0, 1e-12);
    EXPECT_NEAR(goal.position[1], 0.0, 1e-12);
    EXPECT_NEAR(goal.position[2], -0.039, 1e-12);
    ASSERT_EQ(goal.normal.size(), 3U);
    EXPECT_NEAR(goal.normal[2], -1.0, 1e-12);
    EXPECT_TRUE(goal.orientation.empty());

    BoxGoal oriented;
    ASSERT_TRUE(resolver.resolve_goal(snapshot, 0.039, {}, true, robot_msgs::tool_axis::ToolAxis::MinusZ, &oriented,
                                      &error))
        << error;
    ASSERT_EQ(oriented.orientation.size(), 4U);
    tf2::Quaternion q(oriented.orientation[0], oriented.orientation[1], oriented.orientation[2],
                      oriented.orientation[3]);
    const tf2::Vector3 axis = motion_math::tool_axis_from_quaternion(q, robot_msgs::tool_axis::ToolAxis::MinusZ);
    EXPECT_GT(axis.dot(tf2::Vector3(0.0, 0.0, 1.0)), 0.999);

    const std::vector<double> preferred = goal.position;
    EXPECT_NEAR(preferred[2] + 0.10 * goal.normal[2], -0.139, 1e-12);
}

TEST(BoxTarget, RejectsStaleTarget) {
    FakeClock clock;
    FakeFrames frames;
    FakeTargetFaces targets;
    auto ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

    targets.target.valid          = true;
    targets.target.child_frame_id = "target_face";
    targets.target.header.stamp   = ros_clock->now() - rclcpp::Duration::from_seconds(2.0);

    BoxTargetResolver resolver(
        targets, frames, clock, ros_clock, rclcpp::get_logger("tasks_test"),
        BoxTargetConfig{0.1, 0.2, false});

    BoxTargetSnapshot snapshot;
    std::string error;
    EXPECT_FALSE(resolver.acquire("target_face", &snapshot, &error));
    EXPECT_NE(error.find("no valid target"), std::string::npos);
    EXPECT_NE(error.find("age"), std::string::npos);
}

TEST(BoxTarget, AcquireUsesPerStepFrame) {
    FakeClock clock;
    FakeFrames frames;
    FakeTargetFaces targets;
    auto ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

    targets.target.valid          = true;
    targets.target.child_frame_id = "target_face_big";
    targets.target.header.stamp   = ros_clock->now();

    BoxTargetResolver resolver(
        targets, frames, clock, ros_clock, rclcpp::get_logger("tasks_test"), BoxTargetConfig{5.0, 1.0, false});

    BoxTargetSnapshot snapshot;
    std::string error;
    ASSERT_TRUE(resolver.acquire("target_face_big", &snapshot, &error)) << error;
    EXPECT_EQ(snapshot.frame, "target_face_big");

    BoxTargetSnapshot ignored;
    EXPECT_FALSE(resolver.acquire("target_face_sky", &ignored, &error));
    EXPECT_NE(error.find("target_face_sky"), std::string::npos);
}

TEST(BoxTarget, BoxMoveRejectsTargetDriftAfterPregrasp) {
    Harness harness;
    BoxTargetStore store;

    BoxTargetSnapshot previous;
    previous.valid           = true;
    previous.frame           = "target_face";
    previous.face_position   = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    previous.face_quaternion = {0.0, 0.0, 0.0, 1.0};
    previous.stamp           = harness.ros_clock->now() - rclcpp::Duration::from_seconds(2.0);
    store.store(previous);

    harness.targets.target.valid          = true;
    harness.targets.target.child_frame_id = "target_face";
    harness.targets.target.header.stamp   = harness.ros_clock->now();
    harness.frames.lookup_pose            = {0.02, 0.0, 0.0, 0.0, 0.0, 0.0};
    harness.frames.lookup_quaternion      = {0.0, 0.0, 0.0, 1.0};

    BoxMotionConfig config;
    config.frame                    = "target_face";
    config.tool_offset              = 0.039;
    config.target_timeout           = 1.0;
    config.max_age                  = 1.0;
    config.snapshot_drift_tolerance = 0.01;
    config.box_move_tool_axis       = false;
    config.tool_axis                = robot_msgs::tool_axis::ToolAxis::MinusZ;
    config.require_fresh_stamp      = false;
    BoxMotion motion(harness.targets, harness.frames, harness.position_motion, harness.clock,
                     harness.ros_clock, harness.logger, config, &store);

    Step step = make_step("box_move");
    step.duration    = 1.0;
    step.frame       = "target_face";
    step.tool_offset = 0.039;
    step.tolerance   = 0.05;

    const StepResult result = motion.run_box_move(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("target moved"), std::string::npos) << result.message;
}

TEST(BoxTarget, StoreFreshnessAndDrift) {
    auto ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    BoxTargetStore store;

    BoxTargetSnapshot first;
    first.valid           = true;
    first.frame           = "target_face";
    first.face_position   = {0.0, 0.0, 0.0};
    first.face_quaternion = {0.0, 0.0, 0.0, 1.0};
    first.stamp           = ros_clock->now();
    store.store(first);

    BoxTargetSnapshot loaded;
    EXPECT_TRUE(store.load_fresh(1.0, ros_clock, &loaded));
    EXPECT_TRUE(loaded.valid);

    BoxTargetSnapshot stale = first;
    stale.stamp             = ros_clock->now() - rclcpp::Duration::from_seconds(2.0);
    store.store(stale);
    EXPECT_FALSE(store.load_fresh(1.0, ros_clock, &loaded));

    BoxTargetSnapshot moved = first;
    moved.face_position     = {0.02, 0.0, 0.0};
    EXPECT_DOUBLE_EQ(BoxTargetStore::position_distance(first, moved), 0.02);
}
TEST(BoxTarget, BoxLookCachesSnapshotForLaterMove) {
    Harness harness;

    harness.frames.lookup_pose       = {0.75, 0.20, 0.35, 0.0, 0.0, 0.0};
    harness.frames.lookup_quaternion = {0.0, 0.0, 0.0, 1.0};
    harness.targets.target.valid          = true;
    harness.targets.target.child_frame_id = "target_face_big";
    harness.targets.target.header.stamp   = harness.ros_clock->now();

    Step step = make_step("box_look");
    step.frame = "target_face_big";
    std::string error;
    ASSERT_TRUE(harness.box_look.validate(&step, &error)) << error;

    const StepResult result = harness.box_look.run(step);
    ASSERT_TRUE(result.ok) << result.message;

    BoxTargetSnapshot cached;
    ASSERT_TRUE(harness.target_store.peek(&cached));
    EXPECT_EQ(cached.frame, "target_face_big");
    EXPECT_NEAR(cached.face_position[0], 0.75, 1e-9);
    EXPECT_NEAR(cached.face_position[1], 0.20, 1e-9);
    EXPECT_NEAR(cached.face_position[2], 0.35, 1e-9);
}

TEST(BoxTarget, LayerKeyUsesWorldFacePose) {
    FakeClock clock;
    FakeFrames frames;
    FakeTargetFaces targets;
    auto ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

    targets.target.valid          = true;
    targets.target.child_frame_id = "target_face_stack";
    targets.target.header.stamp   = ros_clock->now();
    targets.target.has_box        = true;
    targets.target.position_source = robot_msgs::msg::TargetFace::POS_BOX_TOP;
    targets.target.box_size.z     = 0.35;
    // 光学系箱心假值：旧实现会由此算出 layer 3，世界面心才是正确输入。
    targets.target.box_center.z   = 0.794;

    BoxTargetResolver resolver(
        targets, frames, clock, ros_clock, rclcpp::get_logger("tasks_test"),
        BoxTargetConfig{5.0, 1.0, false});
    BoxTargetSnapshot snapshot;
    std::string error;

    frames.lookup_pose = {0.759, 0.201, 0.35, 0.0, 0.0, 0.0};
    ASSERT_TRUE(resolver.acquire("target_face_stack", &snapshot, &error)) << error;
    EXPECT_EQ(snapshot.layer_key, 1);

    frames.lookup_pose = {0.759, 0.201, 0.70, 0.0, 0.0, 0.0};
    ASSERT_TRUE(resolver.acquire("target_face_stack", &snapshot, &error)) << error;
    EXPECT_EQ(snapshot.layer_key, 2);

    targets.target.position_source = robot_msgs::msg::TargetFace::POS_GROUND_CENTER;
    targets.target.has_box         = false;
    ASSERT_TRUE(resolver.acquire("target_face_stack", &snapshot, &error)) << error;
    EXPECT_EQ(snapshot.layer_key, 0);

    targets.target.position_source = robot_msgs::msg::TargetFace::POS_PNP;
    targets.target.has_box         = true;
    ASSERT_TRUE(resolver.acquire("target_face_stack", &snapshot, &error)) << error;
    EXPECT_EQ(snapshot.layer_key, -1);

    targets.target.position_source = robot_msgs::msg::TargetFace::POS_BOX_TOP;
    targets.target.box_size.z      = 0.0;
    ASSERT_TRUE(resolver.acquire("target_face_stack", &snapshot, &error)) << error;
    EXPECT_EQ(snapshot.layer_key, -1);
}

TEST(BoxTarget, ResolvesCustomOrientationAlongToolAxis) {
    FakeClock clock;
    FakeFrames frames;
    FakeTargetFaces targets;
    auto ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);

    frames.lookup_pose       = {0.75, 0.20, 0.35, 0.0, 0.0, 0.0};
    frames.lookup_quaternion = {0.0, 0.0, 0.0, 1.0};
    targets.target.valid          = true;
    targets.target.child_frame_id = "target_face_big";
    targets.target.header.stamp   = ros_clock->now();

    BoxTargetResolver resolver(targets, frames, clock, ros_clock, rclcpp::get_logger("tasks_test"),
                               BoxTargetConfig{5.0, 1.0, false});

    BoxTargetSnapshot snapshot;
    std::string error;
    ASSERT_TRUE(resolver.acquire("target_face_big", &snapshot, &error)) << error;

    const std::vector<double> custom_orientation = {0.0, -0.7071067811865476, 0.0, 0.7071067811865476};
    BoxGoal goal;
    ASSERT_TRUE(resolver.resolve_goal(snapshot, 0.039, {-0.175, 0.0, 0.275}, custom_orientation, false,
                                      robot_msgs::tool_axis::ToolAxis::MinusZ, &goal, &error))
        << error;

    ASSERT_EQ(goal.position.size(), 3U);
    EXPECT_NEAR(goal.position[0], 0.75 - 0.175 - 0.039, 1e-9);
    EXPECT_NEAR(goal.position[1], 0.20, 1e-9);
    EXPECT_NEAR(goal.position[2], 0.35 + 0.275, 1e-9);
    ASSERT_EQ(goal.orientation.size(), 4U);
    tf2::Quaternion q(goal.orientation[0], goal.orientation[1], goal.orientation[2], goal.orientation[3]);
    const tf2::Vector3 axis = motion_math::tool_axis_from_quaternion(q, robot_msgs::tool_axis::ToolAxis::MinusZ);
    EXPECT_NEAR(axis.x(), 1.0, 1e-9);
    EXPECT_NEAR(axis.y(), 0.0, 1e-9);
    EXPECT_NEAR(axis.z(), 0.0, 1e-9);
}