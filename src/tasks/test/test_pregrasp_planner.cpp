#include <gtest/gtest.h>

#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "task_manager/task_config.hpp"
#include "adapters/controller/ik_client.hpp"
#include "modules/pregrasp_planner.hpp"

#include "fakes.hpp"

namespace {


BoxGoal make_goal() {
    BoxGoal goal;
    goal.position        = {0.0, 0.0, 0.0};
    goal.normal          = {0.0, 0.0, 1.0};
    goal.face_position   = {0.0, 0.0, 0.0, 0.0, 0.0, 0.0};
    goal.face_quaternion = {0.0, 0.0, 0.0, 1.0};
    goal.orientation     = {0.0, 0.0, 0.0, 1.0};
    return goal;
}

PregraspConfig make_pregrasp_config() {
    PregraspConfig config;
    config.distance          = 0.10;
    config.search_radius     = 0.10;
    config.search_step       = 0.01;
    config.search_budget_s   = 15.0;
    config.direction_count   = 8;
    return config;
}

} // namespace

TEST(PregraspPlanner, PreferredPointIsUsedWhenSolvable) {
    FakeClock clock;
    FakeIkClient ik;
    ik.predicate = [](const IkRequest& request) {
        return std::abs(request.pose[2] - 0.10) < 1e-9 && std::abs(request.pose[0]) < 1e-9
               && std::abs(request.pose[1]) < 1e-9;
    };

    const PregraspConfig config = make_pregrasp_config();
    PregraspPlanner planner(ik, clock, rclcpp::get_logger("tasks_test"));
    const PregraspResult result = planner.plan(
        make_goal(), {0, 0, 0, 0, 0}, {0.0, 0.0, 0.25}, {0.0, 0.0, 0.0, 1.0}, true, config);

    EXPECT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.direction, "preferred");
    EXPECT_DOUBLE_EQ(result.offset_distance, 0.0);
    EXPECT_EQ(result.attempts, 1);
    ASSERT_EQ(ik.requests.size(), 1U);
    EXPECT_EQ(ik.requests.front().mode, robot_msgs::srv::SolveIK::Request::MODE_POSITION_TOOL_AXIS);
}

TEST(PregraspPlanner, FallsBackTowardCurrentPositionFirst) {
    FakeClock clock;
    FakeIkClient ik;
    ik.predicate = [](const IkRequest& request) { return request.pose[2] >= 0.11 - 1e-9; };

    const PregraspConfig config = make_pregrasp_config();
    PregraspPlanner planner(ik, clock, rclcpp::get_logger("tasks_test"));
    const PregraspResult result = planner.plan(
        make_goal(), {0, 0, 0, 0, 0}, {0.0, 0.0, 0.25}, {0.0, 0.0, 0.0, 1.0}, true, config);

    EXPECT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.direction, "current");
    EXPECT_NEAR(result.offset_distance, 0.01, 1e-9);
    EXPECT_EQ(result.attempts, 2);
}

TEST(PregraspPlanner, SearchesHemisphereDirections) {
    FakeClock clock;
    FakeIkClient ik;
    ik.predicate = [](const IkRequest& request) { return request.pose[0] > 0.05; };

    PregraspConfig config = make_pregrasp_config();
    config.search_step    = 0.10;
    config.search_radius  = 0.10;

    PregraspPlanner planner(ik, clock, rclcpp::get_logger("tasks_test"));
    const PregraspResult result = planner.plan(
        make_goal(), {0, 0, 0, 0, 0}, {0.0, 0.0, 0.25}, {0.0, 0.0, 0.0, 1.0}, true, config);

    EXPECT_TRUE(result.success) << result.message;
    EXPECT_EQ(result.direction, "dir_0");
    EXPECT_NEAR(result.offset_distance, 0.10, 1e-9);
    EXPECT_EQ(result.attempts, 3);
}

TEST(PregraspPlanner, FailsWhenBudgetExceeded) {
    FakeClock clock;
    FakeIkClient ik;
    ik.predicate        = [](const IkRequest&) { return false; };
    ik.clock            = &clock;
    ik.seconds_per_call = 1.0;

    PregraspConfig config = make_pregrasp_config();
    config.search_budget_s = 0.5;

    PregraspPlanner planner(ik, clock, rclcpp::get_logger("tasks_test"));
    const PregraspResult result = planner.plan(
        make_goal(), {0, 0, 0, 0, 0}, {0.0, 0.0, 0.25}, {0.0, 0.0, 0.0, 1.0}, true, config);

    EXPECT_FALSE(result.success);
    EXPECT_NE(result.message.find("budget"), std::string::npos);
    EXPECT_LE(result.attempts, 2);
}

TEST(PregraspPlanner, RejectsInvalidGoal) {
    FakeClock clock;
    FakeIkClient ik;
    ik.predicate = [](const IkRequest&) { return true; };
    const PregraspConfig config = make_pregrasp_config();
    PregraspPlanner planner(ik, clock, rclcpp::get_logger("tasks_test"));

    BoxGoal goal = make_goal();
    goal.position = {0.0, 0.0};
    const PregraspResult result = planner.plan(
        goal, {0, 0, 0, 0, 0}, {0.0, 0.0, 0.25}, {0.0, 0.0, 0.0, 1.0}, true, config);
    EXPECT_FALSE(result.success);
    EXPECT_TRUE(ik.requests.empty());
}