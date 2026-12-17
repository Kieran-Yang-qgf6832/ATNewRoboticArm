/**
 * @file fakes.hpp
 * @brief 任务层组件单测使用的 fake 实现
 */

#pragma once

#include <deque>
#include <functional>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "steps/common/clock.hpp"
#include "ui/joint_console/console_input.hpp"
#include "ui/joint_console/console_input_factory.hpp"
#include "adapters/controller/ik_client.hpp"
#include "modules/motion_common.hpp"
#include "task_manager/step_handler.hpp"
#include "context/step_interfaces.hpp"

class FakeClock : public ITaskClock {
public:
    bool ros_ok() const override { return ros_ok_; }

    double monotonic_seconds() const override { return now_; }

    void sleep_with_spin(double seconds) override {
        now_ += seconds;
        total_sleep_ += seconds;
    }

    double now_{0.0};
    double total_sleep_{0.0};
    bool ros_ok_{true};
};

class FakeIkClient : public IIkClient {
public:
    std::function<bool(const IkRequest&)> predicate;
    std::vector<IkRequest> requests;
    FakeClock* clock{nullptr};
    double seconds_per_call{0.0};

    IkResponse solve(const IkRequest& request) override {
        requests.push_back(request);
        if (clock != nullptr) {
            clock->now_ += seconds_per_call;
        }
        IkResponse response;
        response.success = predicate ? predicate(request) : false;
        if (response.success) {
            response.joints = request.seed;
        } else {
            response.error_code = robot_msgs::srv::SolveIK::Request::UNREACHABLE;
            response.message    = "unreachable";
        }
        return response;
    }
};

class FakeController : public IControllerStateClient, public IJointStateProvider {
public:
    bool wait_for_service(double) const override { return true; }

    bool set_exp_state(const std::string& state_name, double) override {
        requested_states.push_back(state_name);
        state = state_name;
        return set_result;
    }

    std::string controller_state(double) const override {
        if (auto_idle_on_reset && state == "reset") {
            state = "idel";
        }
        return state;
    }

    bool require_controller_idel(const std::string&, double) const override { return true; }

    void spin_some() override {}

    bool wait_for_joint_states(double) override { return have_joint_states_; }

    bool have_joint_states() const override { return have_joint_states_; }

    const std::vector<double>& joint_positions() const override { return positions; }

    std::vector<std::string> requested_states;
    mutable std::string state{"idel"};
    std::vector<double> positions{0.0, 0.0, 0.0, 0.0, 0.0};
    bool set_result{true};
    bool have_joint_states_{true};
    bool auto_idle_on_reset{false};
};

class FakeTrajectory : public ITrajectorySink {
public:
    bool publish_cart_traj(const std::vector<std::vector<float>>& points, const std::vector<float>& seconds,
                           std::uint8_t mode, double tolerance) const override {
        cart_points   = points;
        cart_seconds  = seconds;
        cart_mode     = mode;
        cart_tolerance = tolerance;
        cart_published = true;
        return publish_result;
    }

    bool publish_joint_traj(const std::vector<std::vector<float>>& points,
                            const std::vector<float>& seconds) const override {
        joint_points    = points;
        joint_seconds   = seconds;
        joint_published = true;
        if (joint_feedback != nullptr && !points.empty()) {
            joint_feedback->assign(points.back().begin(), points.back().end());
        }
        return publish_result;
    }

    bool publish_admittance(const std::vector<std::vector<float>>& points,
                            const std::vector<float>& seconds) const override {
        admittance_points = points;
        admittance_seconds = seconds;
        return publish_result;
    }

    bool publish_joint_waypoints(const std::vector<std::vector<double>>& waypoints,
                                 double) const override {
        joint_waypoints = waypoints;
        return publish_result;
    }

    bool publish_cart_waypoints(const std::vector<std::vector<double>>& waypoints,
                                double) const override {
        cart_waypoints = waypoints;
        return publish_result;
    }

    void clear_waypoint_duration() override { clear_calls++; }

    bool wait_for_waypoint_duration(double, double* duration) override {
        *duration = planned_duration;
        return true;
    }

    mutable std::vector<std::vector<float>> joint_points;
    mutable std::vector<float> joint_seconds;
    mutable std::vector<std::vector<float>> cart_points;
    mutable std::vector<float> cart_seconds;
    mutable std::uint8_t cart_mode{0};
    mutable double cart_tolerance{0.0};
    mutable std::vector<std::vector<float>> admittance_points;
    mutable std::vector<float> admittance_seconds;
    mutable std::vector<std::vector<double>> joint_waypoints;
    mutable std::vector<std::vector<double>> cart_waypoints;
    mutable bool joint_published{false};
    mutable bool cart_published{false};
    mutable int clear_calls{0};
    bool publish_result{true};
    double planned_duration{1.0};
    std::vector<double>* joint_feedback{nullptr};
};

class FakeFrames : public IFrameProvider {
public:
    bool end_effector_pose(std::vector<double>* pose_out) const override {
        if (!pose_queue.empty()) {
            *pose_out = pose_queue.front();
            pose_queue.erase(pose_queue.begin());
        } else {
            *pose_out = pose;
        }
        return pose_result;
    }

    bool end_effector_quaternion(std::vector<double>* quaternion_out) const override {
        *quaternion_out = quaternion;
        return quaternion_result;
    }

    bool end_effector_pose_in(const std::string&, std::vector<double>* pose_out) const override {
        return end_effector_pose(pose_out);
    }

    bool lookup_frame_pose(const std::string&, std::vector<double>* pose_out, std::vector<double>* quaternion_out,
                           rclcpp::Time* stamp) const override {
        if (!lookup_result) {
            return false;
        }
        if (pose_out != nullptr) {
            *pose_out = lookup_pose;
        }
        if (quaternion_out != nullptr) {
            *quaternion_out = lookup_quaternion;
        }
        if (stamp != nullptr) {
            *stamp = rclcpp::Clock(RCL_SYSTEM_TIME).now();
        }
        return true;
    }

    bool lookup_frame_pose_in(const std::string&, const std::string& frame, std::vector<double>* pose_out,
                              std::vector<double>* quaternion_out, rclcpp::Time* stamp) const override {
        return lookup_frame_pose(frame, pose_out, quaternion_out, stamp);
    }

    bool cart_traj_comp_active() const override { return false; }

    bool cart_traj_anchor(std::vector<double>* position, std::vector<double>* quaternion_out) const override {
        if (position != nullptr) {
            *position = std::vector<double>{0.0, 0.0, 0.0};
        }
        if (quaternion_out != nullptr) {
            *quaternion_out = std::vector<double>{0.0, 0.0, 0.0, 1.0};
        }
        return false;
    }

    mutable std::deque<std::vector<double>> pose_queue;
    mutable std::vector<double> pose{0.1, 0.2, 0.3, 0.0, 0.0, 0.0};
    std::vector<double> quaternion{0.0, 0.0, 0.0, 1.0};
    std::vector<double> lookup_pose{0.4, 0.0, 0.2, 0.0, 0.0, 0.0};
    std::vector<double> lookup_quaternion{0.0, 0.0, 0.0, 1.0};
    bool pose_result{true};
    bool quaternion_result{true};
    bool lookup_result{true};
};

class FakeTargetFaces : public ITargetFaceProvider {
public:
    bool latest_target_face(const std::string&, robot_msgs::msg::TargetFace* msg) const override {
        if (!sequence.empty()) {
            *msg = sequence.front();
            sequence.pop_front();
            return true;
        }
        if (!have) {
            return false;
        }
        *msg = target;
        return true;
    }

    mutable std::deque<robot_msgs::msg::TargetFace> sequence;
    bool have{true};
    robot_msgs::msg::TargetFace target;
};

class FakeDetectionModeClient : public IDetectionModeClient {
public:
    bool set_detection_mode(const std::string& mode, std::string* error) override {
        modes.push_back(mode);
        if (!result) {
            if (error != nullptr) {
                *error = fail_message;
            }
            return false;
        }
        return true;
    }

    std::vector<std::string> modes;
    bool result{true};
    std::string fail_message{"detector unavailable"};
};

class FakeToolSink : public IToolSink {
public:
    bool publish_tool(bool on) override {
        published = true;
        last_on   = on;
        return result;
    }

    bool published{false};
    bool last_on{false};
    bool result{true};
};

class FakeConsoleInput : public IConsoleInput {
public:
    bool try_pop_line(std::string* line) override {
        if (lines.empty()) {
            return false;
        }
        *line = lines.front();
        lines.pop_front();
        return true;
    }

    void pump_events() override {}

    bool closed() const override { return is_closed; }

    bool eof() const override { return eof_enabled && lines.empty(); }

    bool available() const override { return available_; }

    std::string error() const override { return error_; }

    bool begin(const std::vector<double>&, std::string*) override { return true; }

    void end() override { ended = true; }

    std::deque<std::string> lines;
    bool eof_enabled{false};
    bool is_closed{false};
    bool available_{true};
    std::string error_;
    bool ended{false};
};

class FakeConsoleInputFactory : public IConsoleInputFactory {
public:
    std::unique_ptr<IConsoleInput> create_terminal() override {
        auto input = std::make_unique<FakeConsoleInput>();
        input->lines = terminal_lines;
        return input;
    }

    std::unique_ptr<IConsoleInput> create_ui(const ConsoleUiOptions&, double) override {
        return std::make_unique<FakeConsoleInput>();
    }

    std::deque<std::string> terminal_lines;
};

class FakeDescriptorHandler : public StepHandler {
public:
    explicit FakeDescriptorHandler(StepDescriptor descriptor)
        : descriptor_(std::move(descriptor)) {}

    const StepDescriptor& descriptor() const override { return descriptor_; }

    bool validate(Step*, std::string*) const override { return true; }

    StepResult run(const Step&) override { return StepResult::success(); }

private:
    StepDescriptor descriptor_;
};