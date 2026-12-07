#ifndef ROBOT_MSGS__TOOL_AXIS_HPP_
#define ROBOT_MSGS__TOOL_AXIS_HPP_

#include <array>
#include <string>

// 工具轴配置契约：末端工具朝向与末端连杆坐标系的哪个轴重合。
// 与 launch_pack/arm_profile.py 的 TOOL_AXES 保持同一组取值。
namespace robot_msgs::tool_axis {

enum class ToolAxis {
    PlusX,
    MinusX,
    PlusY,
    MinusY,
    PlusZ,
    MinusZ,
};

inline bool parse(const std::string& value, ToolAxis* axis) {
    if (axis == nullptr) {
        return false;
    }
    if (value == "plus_x") {
        *axis = ToolAxis::PlusX;
    } else if (value == "minus_x") {
        *axis = ToolAxis::MinusX;
    } else if (value == "plus_y") {
        *axis = ToolAxis::PlusY;
    } else if (value == "minus_y") {
        *axis = ToolAxis::MinusY;
    } else if (value == "plus_z") {
        *axis = ToolAxis::PlusZ;
    } else if (value == "minus_z") {
        *axis = ToolAxis::MinusZ;
    } else {
        return false;
    }
    return true;
}

inline const char* name(ToolAxis axis) {
    switch (axis) {
        case ToolAxis::PlusX:  return "plus_x";
        case ToolAxis::MinusX: return "minus_x";
        case ToolAxis::PlusY:  return "plus_y";
        case ToolAxis::MinusY: return "minus_y";
        case ToolAxis::PlusZ:  return "plus_z";
        case ToolAxis::MinusZ: return "minus_z";
    }
    return "unknown";
}

/// 工具轴在末端连杆坐标系下的单位向量 {x, y, z}。
inline std::array<double, 3> unit(ToolAxis axis) {
    switch (axis) {
        case ToolAxis::PlusX:  return {{ 1.0,  0.0,  0.0}};
        case ToolAxis::MinusX: return {{-1.0,  0.0,  0.0}};
        case ToolAxis::PlusY:  return {{ 0.0,  1.0,  0.0}};
        case ToolAxis::MinusY: return {{ 0.0, -1.0,  0.0}};
        case ToolAxis::PlusZ:  return {{ 0.0,  0.0,  1.0}};
        case ToolAxis::MinusZ: return {{ 0.0,  0.0, -1.0}};
    }
    return {{0.0, 0.0, 1.0}};
}

/// box_move 只验证了 plus_z 透传面姿态与 minus_x 的避奇异对齐。
inline bool supports_box_move(ToolAxis axis) {
    return axis == ToolAxis::PlusZ || axis == ToolAxis::MinusX;
}

}  // namespace robot_msgs::tool_axis

#endif  // ROBOT_MSGS__TOOL_AXIS_HPP_
