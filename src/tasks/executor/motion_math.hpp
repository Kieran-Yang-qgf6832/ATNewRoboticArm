/**
 * @file motion_math.hpp
 * @brief 任务层运动几何工具
 *
 * 旋转向量/四元数转换、工具轴方向与短弧目标构造。从 TaskExecutor 的匿名
 * 命名空间迁出，供各运动组件复用；本文件不依赖 ROS 节点与任务状态。
 */

#pragma once

#include <vector>

#include <robot_msgs/tool_axis.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace motion_math {

constexpr double kPi = 3.14159265358979323846;
constexpr double kDegToRad = kPi / 180.0;
constexpr double kAxisAlignEpsilon = 1e-6;

/// @return 工具轴在末端连杆坐标系下的局部向量
tf2::Vector3 local_tool_axis(robot_msgs::tool_axis::ToolAxis axis);

/// @return 工具轴方向（基座系）；调用方保证四元数已归一化
tf2::Vector3 tool_axis_from_quaternion(const tf2::Quaternion& orientation, robot_msgs::tool_axis::ToolAxis axis);

/// @return 四元数 -> 旋转向量（axis * angle，角度落在 [0, pi]）
std::vector<double> quaternion_to_rotation_vector(const tf2::Quaternion& orientation);

/// @return 旋转向量 -> 四元数
tf2::Quaternion quaternion_from_rotation_vector(const std::vector<double>& rotation_vector);

/// @return 与参考旋转向量最近的等价表示（只调 k=-1/0/1，不改变姿态）
std::vector<double> rotation_vector_near_reference(const std::vector<double>& target,
                                                   const std::vector<double>& reference);

/// @return 只约束工具轴方向的最小旋转目标姿态（旋转向量）；输入非法时返回空
std::vector<double> build_tool_axis_target(const std::vector<double>& start_quaternion,
                                           const std::vector<double>& target_quaternion,
                                           robot_msgs::tool_axis::ToolAxis tool_axis);

/// @return 两个四元数之间的夹角（度）；输入非法时返回 0
double quaternion_angle_deg(const std::vector<double>& from, const std::vector<double>& to);

} // namespace motion_math