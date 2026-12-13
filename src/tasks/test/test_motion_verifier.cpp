#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include <robot_msgs/tool_axis.hpp>

#include "modules/verify/motion_verifier.hpp"

TEST(MotionVerifier, MaxJointError) {
    std::size_t worst = 0;
    EXPECT_DOUBLE_EQ(
        MotionVerifier::max_joint_error({0.0, 1.0, 2.0}, {0.1, 1.3, 1.8}, &worst), 0.3);
    EXPECT_EQ(worst, 1U);
    EXPECT_TRUE(std::isinf(MotionVerifier::max_joint_error({0.0}, {0.0, 1.0})));
}

TEST(MotionVerifier, PositionErrors) {
    const std::vector<double> target{1.0, 2.0, 3.0};
    const std::vector<double> actual{1.1, 1.8, 3.0};
    EXPECT_NEAR(MotionVerifier::position_error(target, actual), std::sqrt(0.01 + 0.04), 1e-12);
    EXPECT_DOUBLE_EQ(MotionVerifier::max_axis_position_error(target, actual), 0.2);
    EXPECT_TRUE(std::isinf(MotionVerifier::max_axis_position_error({1.0}, {1.0})));
}

TEST(MotionVerifier, QuaternionAngle) {
    EXPECT_NEAR(MotionVerifier::quaternion_angle_deg({0, 0, 0, 1}, {0, 0, 0, 1}), 0.0, 1e-12);
    const double angle = MotionVerifier::quaternion_angle_deg(
        {0, 0, 0, 1}, {0, 0, std::sin(M_PI / 4), std::cos(M_PI / 4)});
    EXPECT_NEAR(angle, 90.0, 1e-9);
    EXPECT_TRUE(std::isinf(MotionVerifier::quaternion_angle_deg({0, 0, 0}, {0, 0, 0, 1})));
}

TEST(MotionVerifier, ToolAxisError) {
    double error_deg = -1.0;
    ASSERT_TRUE(MotionVerifier::tool_axis_error_deg(
        {0, 0, 0, 1}, {0, 0, 0, 1}, static_cast<int>(robot_msgs::tool_axis::ToolAxis::PlusZ), &error_deg));
    EXPECT_NEAR(error_deg, 0.0, 1e-12);

    const double s = std::sin(M_PI / 8);
    const double c = std::cos(M_PI / 8);
    ASSERT_TRUE(MotionVerifier::tool_axis_error_deg(
        {0, 0, 0, 1}, {0, s, 0, c}, static_cast<int>(robot_msgs::tool_axis::ToolAxis::PlusZ), &error_deg));
    EXPECT_NEAR(error_deg, 45.0, 1e-9);

    EXPECT_FALSE(
        MotionVerifier::tool_axis_error_deg({0, 0, 0, 0}, {0, 0, 0, 1}, 0, &error_deg));
    EXPECT_FALSE(MotionVerifier::tool_axis_error_deg({0, 0, 0, 1}, {0, 0, 0, 1}, 0, nullptr));
}