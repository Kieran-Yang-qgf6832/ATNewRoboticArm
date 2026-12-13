#include "modules/box_orientation.hpp"

#include <algorithm>
#include <cmath>

#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

bool make_box_tool_orientation(const std::vector<double>& face_quaternion,
                               robot_msgs::tool_axis::ToolAxis tool_axis,
                               std::vector<double>* tool_quaternion) {
    if (tool_quaternion == nullptr || face_quaternion.size() != 4) {
        return false;
    }
    for (const double value : face_quaternion) {
        if (!std::isfinite(value)) {
            return false;
        }
    }

    tf2::Quaternion q_face(face_quaternion[0], face_quaternion[1], face_quaternion[2], face_quaternion[3]);
    if (!(q_face.length() > 1e-9)) {
        return false;
    }
    q_face.normalize();

    const auto components = robot_msgs::tool_axis::unit(tool_axis);
    const tf2::Vector3 local(components[0], components[1], components[2]);
    // target_face 的 +Z 约定为指向箱内，工具轴与它同向即指向箱体表面。
    const tf2::Vector3 desired(0.0, 0.0, 1.0);

    const double dot = std::clamp(local.dot(desired), -1.0, 1.0);
    tf2::Quaternion q_align;
    if (dot > 1.0 - 1e-12) {
        q_align = tf2::Quaternion::getIdentity();
    } else if (dot < -1.0 + 1e-12) {
        // 反平行（如 minus_z）：最小旋转的轴不唯一。任取一个与工具轴不平行的
        // 参考轴叉乘，得到确定的垂直轴；滚转不参与 5 维约束，选择不影响落点。
        const tf2::Vector3 reference =
            std::abs(local.x()) < 0.9 ? tf2::Vector3(1.0, 0.0, 0.0) : tf2::Vector3(0.0, 1.0, 0.0);
        tf2::Vector3 axis = local.cross(reference);
        axis.normalize();
        q_align = tf2::Quaternion(axis, M_PI);
    } else {
        tf2::Vector3 axis = local.cross(desired);
        axis.normalize();
        q_align = tf2::Quaternion(axis, std::acos(dot));
    }
    q_align.normalize();

    tf2::Quaternion q_tool = q_face * q_align;
    q_tool.normalize();
    *tool_quaternion = {q_tool.x(), q_tool.y(), q_tool.z(), q_tool.w()};
    return true;
}
