#include "task_mapping_factory.hpp"

#include <stdexcept>

#include <robot_msgs/tool_axis.hpp>

#include "default4dof_task.hpp"
#include "default6dof_task.hpp"
#include "xz_axis2d_task.hpp"

std::shared_ptr<TaskMapping> make_task_mapping(const std::string& task_mapping,
                                                const std::string& tool_axis_name) {
    robot_msgs::tool_axis::ToolAxis tool_axis;
    if (!robot_msgs::tool_axis::parse(tool_axis_name, &tool_axis)) {
        throw std::runtime_error(
            "tool_axis='" + tool_axis_name + "' 非法或缺失：臂型配置必须提供 "
            "plus_x/minus_x/plus_y/minus_y/plus_z/minus_z");
    }
    const auto local_components = robot_msgs::tool_axis::unit(tool_axis);
    const Eigen::Vector3d local_tool_axis(local_components[0], local_components[1], local_components[2]);

    if (task_mapping == "full_6dof") {
        auto mapping = std::make_shared<Default6DofTaskSpaceMapping>();
        mapping->set_tool_axis(local_tool_axis);
        return mapping;
    }
    if (task_mapping == "tool_axis_5d") {
        auto mapping = std::make_shared<Default6DofTaskSpaceMapping>();
        mapping->set_roll_free(true);
        mapping->set_tool_axis(local_tool_axis);
        return mapping;
    }
    if (task_mapping == "xyz_q4") {
        return std::make_shared<Default4DofTaskSpaceMapping>();
    }
    if (task_mapping == "xz_axis2d") {
        if (tool_axis != robot_msgs::tool_axis::ToolAxis::MinusX) {
            throw std::runtime_error("xz_axis2d 只支持 tool_axis=minus_x，收到 '" + tool_axis_name + "'");
        }
        return std::make_shared<XZAxis2DTaskMapping>();
    }
    throw std::runtime_error("task_mapping must be full_6dof, tool_axis_5d, xyz_q4 or xz_axis2d");
}