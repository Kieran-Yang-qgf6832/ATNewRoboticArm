#include "modules/box_target.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <string>
#include <utility>

#include <robot_msgs/msg/target_face.hpp>
#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

#include "modules/box_orientation.hpp"
#include "modules/motion_common.hpp"
#include "modules/motion_math.hpp"

namespace {

/// 堆塔层号：0=绿心，1=底层顶，2=中层顶；无法判断时返回 -1。
/// face_pose 是 TF 查到的基座系世界面心；TargetFace.box_center 是相机光学系，
/// 不能用来推世界高度。stack 模式只发顶面，face_z / size_z 即层号。
int layer_key_from_target(const robot_msgs::msg::TargetFace& target,
                          const std::vector<double>& face_pose) {
    if (!target.has_box || target.position_source == robot_msgs::msg::TargetFace::POS_GROUND_CENTER) {
        return 0;
    }
    if (target.position_source != robot_msgs::msg::TargetFace::POS_BOX_TOP
        || face_pose.size() < 3) {
        return -1;
    }
    const double size_z = target.box_size.z;
    if (!(size_z > 1e-6)) {
        return -1;
    }
    return static_cast<int>(std::round(face_pose[2] / size_z));
}

} // namespace

void BoxTargetStore::store(const BoxTargetSnapshot& snapshot) {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_ = snapshot;
}

void BoxTargetStore::clear() {
    std::lock_guard<std::mutex> lock(mutex_);
    snapshot_ = BoxTargetSnapshot{};
}

bool BoxTargetStore::peek(BoxTargetSnapshot* snapshot) const {
    if (snapshot == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!snapshot_.valid) {
        return false;
    }
    *snapshot = snapshot_;
    return true;
}

bool BoxTargetStore::load_fresh(double max_age, const rclcpp::Clock::SharedPtr& clock,
                                BoxTargetSnapshot* snapshot) const {
    if (snapshot == nullptr || clock == nullptr) {
        return false;
    }
    std::lock_guard<std::mutex> lock(mutex_);
    if (!snapshot_.valid) {
        return false;
    }
    const double age = (clock->now() - snapshot_.stamp).seconds();
    if (std::abs(age) > max_age) {
        return false;
    }
    *snapshot = snapshot_;
    snapshot->age = age;
    return true;
}

double BoxTargetStore::position_distance(const BoxTargetSnapshot& a, const BoxTargetSnapshot& b) {
    if (a.face_position.size() < 3 || b.face_position.size() < 3) {
        return std::numeric_limits<double>::infinity();
    }
    const double dx = a.face_position[0] - b.face_position[0];
    const double dy = a.face_position[1] - b.face_position[1];
    const double dz = a.face_position[2] - b.face_position[2];
    return std::sqrt(dx * dx + dy * dy + dz * dz);
}

BoxTargetResolver::BoxTargetResolver(ITargetFaceProvider& targets, IFrameProvider& frames, ITaskClock& clock,
                                     rclcpp::Clock::SharedPtr ros_clock, rclcpp::Logger logger,
                                     BoxTargetConfig config)
    : targets_(targets)
    , frames_(frames)
    , clock_(clock)
    , ros_clock_(std::move(ros_clock))
    , logger_(logger)
    , config_(std::move(config)) {}

bool BoxTargetResolver::acquire(const std::string& frame, BoxTargetSnapshot* snapshot, std::string* error,
                                std::vector<std::string>* terminal_issues) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (snapshot == nullptr || ros_clock_ == nullptr || frame.empty()) {
        return fail("internal error: missing target frame, snapshot or ROS clock");
    }

    const double deadline    = clock_.monotonic_seconds() + config_.target_timeout;
    const rclcpp::Time acquire_start = ros_clock_->now();
    robot_msgs::msg::TargetFace target;
    std::vector<double> face_pose;
    std::vector<double> face_quaternion;
    rclcpp::Time tf_stamp;
    double target_age = 0.0;
    bool have_target  = false;
    std::string last_reason = "no TargetFace message received yet";

    while (clock_.ros_ok()) {
        if (targets_.latest_target_face(frame, &target)) {
            if (!target.valid) {
                const auto terminal = std::find_if(
                    target.issues.begin(), target.issues.end(), [](const std::string& issue) {
                        return issue == "stack-full" || issue == "stack-overflow";
                    });
                if (terminal != target.issues.end()) {
                    if (terminal_issues != nullptr) {
                        *terminal_issues = target.issues;
                    }
                    last_reason = "TargetFace.valid=false with terminal issue '" + *terminal + "'";
                    break;
                }
                last_reason = "TargetFace.valid=false";
            } else if (target.child_frame_id != frame) {
                last_reason = "TargetFace.child_frame_id='" + target.child_frame_id + "' != '" + frame + "'";
            } else {
                const rclcpp::Time stamp(target.header.stamp, ros_clock_->get_clock_type());
                const double age = (ros_clock_->now() - stamp).seconds();
                if (std::abs(age) > config_.max_age) {
                    last_reason = "TargetFace stamp age " + format_number(age, 3) + " s exceeds max_age "
                                  + format_number(config_.max_age, 3) + " s (check use_sim_time)";
                } else if (config_.require_fresh_stamp && stamp < acquire_start) {
                    last_reason = "TargetFace stamp is older than this acquire start "
                                  "(waiting for a fresh frame; check use_sim_time)";
                } else if (frames_.lookup_frame_pose(frame, &face_pose, &face_quaternion, &tf_stamp)) {
                    const double tf_age = (ros_clock_->now() - tf_stamp).seconds();
                    if (std::abs(tf_age) <= config_.max_age) {
                        target_age  = age;
                        have_target = true;
                        break;
                    }
                    last_reason = "TF stamp age " + format_number(tf_age, 3) + " s exceeds max_age "
                                  + format_number(config_.max_age, 3) + " s";
                } else {
                    last_reason = "TF base_link -> " + frame + " is not available yet";
                }
            }
        }
        if (clock_.monotonic_seconds() >= deadline) {
            break;
        }
        clock_.sleep_with_spin(0.02);
    }

    if (!have_target) {
        return fail(
            "no valid target in frame '" + frame + "' within " + format_number(config_.target_timeout, 2)
            + " s (last state: " + last_reason + "); check the detector, the frame name and use_sim_time");
    }

    snapshot->valid            = true;
    snapshot->frame            = frame;
    snapshot->face_position    = std::move(face_pose);
    snapshot->face_quaternion  = std::move(face_quaternion);
    snapshot->stamp            = tf_stamp;
    snapshot->age              = target_age;
    snapshot->layer_key        = layer_key_from_target(target, snapshot->face_position);
    snapshot->issues           = target.issues;
    return true;
}

bool BoxTargetResolver::resolve_goal(const BoxTargetSnapshot& snapshot, double tool_offset,
                                     const std::vector<double>& offset, bool constrain_tool_axis,
                                     robot_msgs::tool_axis::ToolAxis tool_axis, BoxGoal* goal,
                                     std::string* error) const {
    return resolve_goal(snapshot, tool_offset, offset, {}, constrain_tool_axis, tool_axis, goal, error);
}

bool BoxTargetResolver::resolve_goal(const BoxTargetSnapshot& snapshot, double tool_offset,
                                     const std::vector<double>& offset, const std::vector<double>& orientation_override,
                                     bool constrain_tool_axis, robot_msgs::tool_axis::ToolAxis tool_axis,
                                     BoxGoal* goal, std::string* error) const {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (goal == nullptr) {
        return fail("internal error: null BoxGoal");
    }
    if (!snapshot.valid || snapshot.face_position.size() < 3 || snapshot.face_quaternion.size() != 4) {
        return fail("internal error: invalid box target snapshot");
    }
    for (const double value : snapshot.face_quaternion) {
        if (!std::isfinite(value)) {
            return fail("box target quaternion contains a non-finite value");
        }
    }

    tf2::Quaternion q_face(snapshot.face_quaternion[0], snapshot.face_quaternion[1], snapshot.face_quaternion[2],
                           snapshot.face_quaternion[3]);
    if (!(q_face.length2() > 1e-12)) {
        return fail("box target quaternion is degenerate");
    }
    q_face.normalize();
    tf2::Vector3 face_z = tf2::Matrix3x3(q_face) * tf2::Vector3(0.0, 0.0, 1.0);
    if (face_z.length() < 1e-9) {
        return fail("box target orientation is degenerate; cannot compute standoff");
    }
    face_z.normalize();
    const tf2::Vector3 normal_base = -face_z;

    std::vector<double> position;
    tf2::Quaternion q_tool(0.0, 0.0, 0.0, 1.0);
    bool has_custom_orientation = false;
    if (!orientation_override.empty()) {
        if (orientation_override.size() != 4) {
            return fail("orientation override must be a quaternion [x, y, z, w]");
        }
        for (const double value : orientation_override) {
            if (!std::isfinite(value)) {
                return fail("orientation override contains a non-finite value");
            }
        }
        q_tool = tf2::Quaternion(orientation_override[0], orientation_override[1], orientation_override[2],
                                 orientation_override[3]);
        if (!(q_tool.length2() > 1e-12)) {
            return fail("orientation override is degenerate");
        }
        q_tool.normalize();
        const tf2::Vector3 tool_axis_world = motion_math::tool_axis_from_quaternion(q_tool, tool_axis);
        position = {
            snapshot.face_position[0] - tool_offset * tool_axis_world.x(),
            snapshot.face_position[1] - tool_offset * tool_axis_world.y(),
            snapshot.face_position[2] - tool_offset * tool_axis_world.z(),
        };
        has_custom_orientation = true;
    } else {
        position = {
            snapshot.face_position[0] + tool_offset * normal_base.x(),
            snapshot.face_position[1] + tool_offset * normal_base.y(),
            snapshot.face_position[2] + tool_offset * normal_base.z(),
        };
    }
    for (std::size_t i = 0; i < offset.size() && i < 3; ++i) {
        position[i] += offset[i];
    }

    goal->position           = position;
    goal->orientation.clear();
    goal->face_position      = snapshot.face_position;
    goal->face_quaternion    = snapshot.face_quaternion;
    goal->normal             = {normal_base.x(), normal_base.y(), normal_base.z()};
    goal->age                = snapshot.age;

    if (has_custom_orientation) {
        goal->orientation = {q_tool.x(), q_tool.y(), q_tool.z(), q_tool.w()};
    } else if (constrain_tool_axis) {
        if (!make_box_tool_orientation(snapshot.face_quaternion, tool_axis, &goal->orientation)) {
            return fail("cannot derive a tool orientation for tool_axis="
                        + std::string(robot_msgs::tool_axis::name(tool_axis)));
        }
    }
    return true;
}
