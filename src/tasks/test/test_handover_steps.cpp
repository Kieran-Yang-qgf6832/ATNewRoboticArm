// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#include <gtest/gtest.h>

#include <string>
#include <vector>

#include "context/task_blackboard_keys.hpp"
#include "task_manager/step_fields.hpp"

#include "harness.hpp"

TEST(HandoverSelect, WritesCategoryAndTargetFrame) {
    Harness harness;
    harness.console_input_factory.terminal_lines = {"1"};

    Step step = make_step("handover_select");
    PayloadSpec big_payload;
    big_payload.mass     = 0.3;
    big_payload.size     = {0.35, 0.35, 0.35};
    big_payload.offset   = {0.0, 0.0, -0.216};
    big_payload.valid    = true;
    step.payloads["big"] = big_payload;
    std::string error;
    ASSERT_TRUE(harness.handover_select.validate(&step, &error)) << error;

    const StepResult result = harness.handover_select.run(step);
    ASSERT_TRUE(result.ok) << result.message;

    std::string category;
    std::string frame;
    ASSERT_TRUE(harness.context.get_string(task_blackboard_keys::kHandoverCategory, &category));
    ASSERT_TRUE(harness.context.get_string(task_blackboard_keys::kHandoverTargetFrame, &frame));
    EXPECT_EQ(category, "big");
    EXPECT_EQ(frame, "target_face_big");
    EXPECT_FALSE(harness.context.get_bool(task_blackboard_keys::kHandoverQuit, false));
}

TEST(HandoverSelect, QuitSetsSharedFlag) {
    Harness harness;
    harness.console_input_factory.terminal_lines = {"q"};

    Step step = make_step("handover_select");
    std::string error;
    ASSERT_TRUE(harness.handover_select.validate(&step, &error)) << error;

    const StepResult result = harness.handover_select.run(step);
    ASSERT_TRUE(result.ok) << result.message;
    EXPECT_TRUE(harness.context.get_bool(task_blackboard_keys::kHandoverQuit, false));
}

TEST(PlaceBack, UsesCategoryAndLayerThenIncrementsCount) {
    Harness harness;
    harness.trajectory.joint_feedback = &harness.controller.positions;

    TaskTargets targets;
    targets.points["ready"] = {0.0, 0.0, 0.0, 0.0, 0.0};
    harness.context.reset_for_task(TaskParams{}, targets);
    harness.context.set_string(task_blackboard_keys::kHandoverCategory, "big");
    harness.context.set_int(task_blackboard_keys::kHandoverBigDone, 0);

    Step step = make_step("place_back");
    step.duration  = 0.1;
    step.tolerance = 0.05;
    PlacePose first;
    first.above   = {0.1, 0.2, 0.3, 0.4, 0.5};
    first.descend = 0.05;
    PlacePose second;
    second.above   = {0.2, 0.3, 0.4, 0.5, 0.6};
    second.descend = 0.061;
    step.places["big"] = {first, second};

    std::string error;
    ASSERT_TRUE(harness.place_back.validate(&step, &error)) << error;
    harness.frames.pose_queue.push_back({0.0, 0.0, 0.0, 0.0, 0.0, 0.0});

    const StepResult result = harness.place_back.run(step);
    ASSERT_TRUE(result.ok) << result.message;
    EXPECT_EQ(harness.context.get_int(task_blackboard_keys::kHandoverBigDone, 0), 1);
    EXPECT_FALSE(harness.tool_sink.last_on);
    EXPECT_TRUE(harness.trajectory.joint_published);
    EXPECT_TRUE(harness.trajectory.cart_published);
}

TEST(PlaceBack, ValidationRejectsMissingPlacesAndWrongJointCount) {
    Harness harness;
    std::string error;

    Step missing = make_step("place_back");
    EXPECT_FALSE(harness.place_back.validate(&missing, &error));
    EXPECT_NE(error.find("non-empty 'places'"), std::string::npos) << error;

    Step wrong = make_step("place_back");
    wrong.places["big"] = {PlacePose{{0.0, 1.0}, 0.05}};
    EXPECT_FALSE(harness.place_back.validate(&wrong, &error));
    EXPECT_NE(error.find("needs 5 joint values"), std::string::npos) << error;

    Step extra = make_step("place_back");
    extra.places["big"] = {PlacePose{{0.0, 1.0, 2.0, 3.0, 4.0}, 0.05}};
    extra.offset        = {0.0, 0.0, 0.0};
    EXPECT_FALSE(harness.place_back.validate(&extra, &error));
    EXPECT_NE(error.find("accepts only"), std::string::npos) << error;
}

TEST(AutoFrame, BoxMoveAndPregraspAcceptAuto) {
    Harness harness;
    std::string error;

    Step move = make_step("box_move");
    move.duration = 1.0;
    move.frame    = task_blackboard_keys::kFrameAuto;
    ASSERT_TRUE(harness.box_move.validate(&move, &error)) << error;
    EXPECT_EQ(move.frame, task_blackboard_keys::kFrameAuto);

    Step pregrasp = make_step("box_pregrasp");
    pregrasp.frame = task_blackboard_keys::kFrameAuto;
    ASSERT_TRUE(harness.box_pregrasp.validate(&pregrasp, &error)) << error;
    EXPECT_EQ(pregrasp.frame, task_blackboard_keys::kFrameAuto);
}