/**
 * @file box_orientation.hpp
 * @brief box_move 的末端工具朝向推导
 *
 * box_move 的语义是「工具的 tool_axis 与目标面的 +Z 同向」：target_face 的 +Z
 * 约定为指向箱内（检测器已把 -normal 写进面帧 +Z），因此工具尖端沿 tool_axis
 * 指向箱体表面。这里不依赖任何 ROS 接口，便于单元测试逐个轴验证。
 */

#pragma once

#include <vector>

#include <robot_msgs/tool_axis.hpp>

/**
 * @brief 由目标面姿态与工具轴构造 box_move 的末端姿态
 *
 * 构造 q_tool = q_face · R，其中 R 把末端连杆系下的 tool_axis 旋到目标面帧的
 * +Z。绕工具轴自身的滚转不约束：调用方仍以 5 维（位置 + 工具轴）轨迹下发，
 * 滚转由控制器零空间决定。
 *
 * @param face_quaternion 基座系下 target_face 的姿态 [x, y, z, w]
 * @param tool_axis       臂型配置的工具轴（六种取值都支持）
 * @param tool_quaternion 输出：基座系下末端连杆姿态 [x, y, z, w]（已归一化）
 * @return false 输入非法（长度不是 4、含非有限值或四元数范数为 0）
 */
bool make_box_tool_orientation(const std::vector<double>& face_quaternion,
                               robot_msgs::tool_axis::ToolAxis tool_axis,
                               std::vector<double>* tool_quaternion);
