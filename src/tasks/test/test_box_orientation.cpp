#include <gtest/gtest.h>

#include <cmath>
#include <limits>
#include <vector>

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include <robot_msgs/tool_axis.hpp>

#include "modules/box_orientation.hpp"

namespace {

const std::vector<robot_msgs::tool_axis::ToolAxis> kAllToolAxes = {
    robot_msgs::tool_axis::ToolAxis::PlusX,  robot_msgs::tool_axis::ToolAxis::MinusX,
    robot_msgs::tool_axis::ToolAxis::PlusY,  robot_msgs::tool_axis::ToolAxis::MinusY,
    robot_msgs::tool_axis::ToolAxis::PlusZ,  robot_msgs::tool_axis::ToolAxis::MinusZ,
};

/// 工具轴与面 +Z 的夹角（度）。用 atan2(|cross|, dot) 而不是 acos，避免
/// 夹角接近 0 时 acos 的病态放大，能真实反映 1e-6° 量级的残差。
double axis_error_deg(const tf2::Quaternion& q_face, const tf2::Quaternion& q_tool,
                      robot_msgs::tool_axis::ToolAxis tool_axis) {
    const auto components = robot_msgs::tool_axis::unit(tool_axis);
    const tf2::Vector3 local(components[0], components[1], components[2]);
    const tf2::Vector3 face_z =
        (tf2::Matrix3x3(q_face) * tf2::Vector3(0.0, 0.0, 1.0)).normalized();
    const tf2::Vector3 tool = (tf2::Matrix3x3(q_tool) * local).normalized();
    return std::atan2(tool.cross(face_z).length(), tool.dot(face_z)) * 180.0 / M_PI;
}

std::vector<std::vector<double>> faceQuaternions() {
    // 单位姿态 + 绕 x / y / z 的若干旋转 + 一个复合姿态。
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, 0.0);
    const tf2::Quaternion identity = q;
    q.setRPY(0.3, 0.0, 0.0);
    const tf2::Quaternion about_x = q;
    q.setRPY(0.0, -0.7, 0.0);
    const tf2::Quaternion about_y = q;
    q.setRPY(0.0, 0.0, 2.4);
    const tf2::Quaternion about_z = q;
    q.setRPY(0.4, -0.6, 1.1);
    const tf2::Quaternion combined = q;

    std::vector<std::vector<double>> result;
    for (const tf2::Quaternion& face : {identity, about_x, about_y, about_z, combined}) {
        result.push_back({face.x(), face.y(), face.z(), face.w()});
    }
    return result;
}

}  // namespace

TEST(BoxOrientation, AllToolAxesAlignWithFaceZ) {
    for (const auto tool_axis : kAllToolAxes) {
        for (const auto& face_quaternion : faceQuaternions()) {
            std::vector<double> tool_quaternion;
            ASSERT_TRUE(make_box_tool_orientation(face_quaternion, tool_axis, &tool_quaternion))
                << robot_msgs::tool_axis::name(tool_axis);
            ASSERT_EQ(tool_quaternion.size(), 4u);

            tf2::Quaternion q_face(face_quaternion[0], face_quaternion[1], face_quaternion[2],
                                   face_quaternion[3]);
            q_face.normalize();
            tf2::Quaternion q_tool(tool_quaternion[0], tool_quaternion[1], tool_quaternion[2],
                                   tool_quaternion[3]);
            EXPECT_NEAR(q_tool.length(), 1.0, 1e-12);
            q_tool.normalize();

            const double error_deg = axis_error_deg(q_face, q_tool, tool_axis);
            EXPECT_LT(error_deg, 1e-6)
                << "tool_axis=" << robot_msgs::tool_axis::name(tool_axis)
                << " face=" << face_quaternion[0] << "," << face_quaternion[1] << ","
                << face_quaternion[2] << "," << face_quaternion[3];
        }
    }
}

TEST(BoxOrientation, RejectsInvalidInput) {
    std::vector<double> output;
    EXPECT_FALSE(make_box_tool_orientation({}, robot_msgs::tool_axis::ToolAxis::PlusZ, &output));
    EXPECT_FALSE(make_box_tool_orientation({0.0, 0.0, 0.0}, robot_msgs::tool_axis::ToolAxis::PlusZ, &output));
    EXPECT_FALSE(make_box_tool_orientation({0.0, 0.0, 0.0, 0.0}, robot_msgs::tool_axis::ToolAxis::PlusZ, &output));
    EXPECT_FALSE(make_box_tool_orientation(
        {0.0, 0.0, 0.0, std::numeric_limits<double>::quiet_NaN()},
        robot_msgs::tool_axis::ToolAxis::PlusZ, &output));
    EXPECT_FALSE(make_box_tool_orientation({0.0, 0.0, 0.0, 1.0}, robot_msgs::tool_axis::ToolAxis::PlusZ, nullptr));
}
