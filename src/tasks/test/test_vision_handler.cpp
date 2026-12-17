#include <gtest/gtest.h>

#include <string>

#include "harness.hpp"

namespace {

robot_msgs::msg::TargetFace make_target(const std::string& frame, int stamp_sec, bool valid = true) {
    robot_msgs::msg::TargetFace target;
    target.header.stamp.sec = stamp_sec;
    target.header.stamp.nanosec = 0;
    target.child_frame_id = frame;
    target.valid = valid;
    target.mode = robot_msgs::msg::TargetFace::MODE_SINGLE;
    return target;
}

}  // namespace

TEST(VisionHandlerValidation, RequiresActionAndValidModes) {
    Harness harness;
    std::string error;

    Step missing_action = make_step("vision");
    EXPECT_FALSE(harness.vision.validate(&missing_action, &error));
    EXPECT_NE(error.find("requires an 'action'"), std::string::npos);

    Step bad_action = make_step("vision");
    bad_action.action = "run";
    EXPECT_FALSE(harness.vision.validate(&bad_action, &error));
    EXPECT_NE(error.find("start / switch / stop"), std::string::npos);

    Step start_missing_mode = make_step("vision");
    start_missing_mode.action = "start";
    EXPECT_FALSE(harness.vision.validate(&start_missing_mode, &error));
    EXPECT_NE(error.find("requires mode"), std::string::npos);

    Step start_ground = make_step("vision");
    start_ground.action = "start";
    start_ground.mode = "ground";
    EXPECT_TRUE(harness.vision.validate(&start_ground, &error)) << error;

    Step switch_big_top = make_step("vision");
    switch_big_top.action = "switch";
    switch_big_top.mode = "big_top";
    EXPECT_TRUE(harness.vision.validate(&switch_big_top, &error)) << error;

    Step stop_idle = make_step("vision");
    stop_idle.action = "stop";
    stop_idle.mode = "idle";
    EXPECT_TRUE(harness.vision.validate(&stop_idle, &error)) << error;

    Step stop_ground = make_step("vision");
    stop_ground.action = "stop";
    stop_ground.mode = "ground";
    EXPECT_FALSE(harness.vision.validate(&stop_ground, &error));
    EXPECT_NE(error.find("implies mode 'idle'"), std::string::npos);

    Step extra_field = make_step("vision");
    extra_field.action = "start";
    extra_field.mode = "ground";
    extra_field.offset = {0.0, 0.0, 0.0};
    EXPECT_FALSE(harness.vision.validate(&extra_field, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos);
}

TEST(VisionHandlerRun, StartWaitsThreeConsecutiveValidFrames) {
    Harness harness;
    harness.targets.have = false;
    harness.targets.sequence = {
        make_target("target_face_ground", 1),
        make_target("target_face_ground", 2),
        make_target("target_face_ground", 3),
    };

    Step step = make_step("vision");
    step.action = "start";
    step.mode = "ground";
    step.timeout = 0.5;

    const StepResult result = harness.vision.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    ASSERT_EQ(harness.detection_mode_client.modes.size(), 1U);
    EXPECT_EQ(harness.detection_mode_client.modes.front(), "ground");
}

TEST(VisionHandlerRun, SwitchUsesBigTopFrame) {
    Harness harness;
    harness.targets.have = false;
    harness.targets.sequence = {
        make_target("target_face_big_top", 1),
        make_target("target_face_big_top", 2),
        make_target("target_face_big_top", 3),
    };

    Step step = make_step("vision");
    step.action = "switch";
    step.mode = "big_top";
    step.timeout = 0.5;

    const StepResult result = harness.vision.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    ASSERT_EQ(harness.detection_mode_client.modes.size(), 1U);
    EXPECT_EQ(harness.detection_mode_client.modes.front(), "big_top");
}

TEST(VisionHandlerRun, TimesOutWithoutConsecutiveTargets) {
    Harness harness;
    harness.targets.have = false;

    Step step = make_step("vision");
    step.action = "start";
    step.mode = "ground";
    step.timeout = 0.1;

    const StepResult result = harness.vision.run(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("consecutive"), std::string::npos);
    ASSERT_EQ(harness.detection_mode_client.modes.size(), 1U);
    EXPECT_EQ(harness.detection_mode_client.modes.front(), "ground");
}

TEST(VisionHandlerRun, InvalidFrameDoesNotCount) {
    Harness harness;
    harness.targets.have = false;
    harness.targets.sequence = {
        make_target("target_face_ground", 1, false),
        make_target("target_face_ground", 2, false),
        make_target("target_face_ground", 3, false),
    };

    Step step = make_step("vision");
    step.action = "start";
    step.mode = "ground";
    step.timeout = 0.1;

    EXPECT_FALSE(harness.vision.run(step).ok);
}

TEST(VisionHandlerRun, StopSwitchesIdleAndClearsCache) {
    Harness harness;
    BoxTargetSnapshot snapshot;
    snapshot.valid = true;
    snapshot.frame = "target_face_ground";
    snapshot.face_position = {0.75, 0.20, 0.0};
    snapshot.face_quaternion = {0.0, 0.0, 0.0, 1.0};
    harness.target_store.store(snapshot);

    Step step = make_step("vision");
    step.action = "stop";

    const StepResult result = harness.vision.run(step);
    EXPECT_TRUE(result.ok) << result.message;
    ASSERT_EQ(harness.detection_mode_client.modes.size(), 1U);
    EXPECT_EQ(harness.detection_mode_client.modes.front(), "idle");
    EXPECT_FALSE(harness.target_store.peek(&snapshot));
}

TEST(VisionHandlerRun, ServiceFailurePropagates) {
    Harness harness;
    harness.detection_mode_client.result = false;

    Step step = make_step("vision");
    step.action = "start";
    step.mode = "ground";
    step.timeout = 0.1;

    const StepResult result = harness.vision.run(step);
    EXPECT_FALSE(result.ok);
    EXPECT_NE(result.message.find("detector unavailable"), std::string::npos);
}