#include "task_executor.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <exception>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <yaml-cpp/yaml.h>

#include "box_motion.hpp"
#include "box_target.hpp"
#include "cart_motion.hpp"
#include "clock.hpp"
#include "config/task_config_loader.hpp"
#include "io/console_input_factory.hpp"
#include "io/ik_client.hpp"

#include "io/tool_command_publisher.hpp"
#include "joint_console_motion.hpp"
#include "pregrasp_planner.hpp"
#include "joint_motion.hpp"
#include "motion_common.hpp"
#include "position_motion.hpp"
#include "steps/box_move/box_move_handler.hpp"
#include "steps/box_pregrasp/box_pregrasp_handler.hpp"
#include "steps/cart_move/task_space_move_handler.hpp"
#include "steps/cart_waypoints/cart_waypoints_handler.hpp"
#include "steps/idel/idel_handler.hpp"
#include "steps/joint_console/joint_console_handler.hpp"
#include "steps/joint_move/joint_move_handler.hpp"
#include "steps/joint_waypoints/joint_waypoints_handler.hpp"
#include "steps/measure/measure_handler.hpp"
#include "steps/pos_move/pos_move_handler.hpp"
#include "steps/reset/reset_handler.hpp"
#include "steps/teach/teach_handler.hpp"
#include "steps/tool/tool_handler.hpp"
#include "steps/wait/wait_handler.hpp"
#include "timed_state_motion.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace {

/// 控制器空闲状态名；所有任务都从这里开始、失败后回到这里。
const char kIdleState[] = "idel";

/// 把字符串列表拼成便于日志阅读的形式。
std::string join(const std::vector<std::string>& values) {
    std::string text;
    for (std::size_t i = 0; i < values.size(); ++i) {
        text += (i == 0 ? "" : ", ");
        text += values[i];
    }
    return text;
}

/// 定位用的前缀：序列名 + 步骤序号 + YAML 行号。
std::string locate(const std::string& sequence, std::size_t index, const Step& step) {
    return "sequence '" + sequence + "' step #" + std::to_string(index + 1) + " (line " + std::to_string(step.yaml_line) + ", type '"
         + step.type + "')";
}


} // namespace

TaskExecutor::TaskExecutor(const rclcpp::Node::SharedPtr& node, TaskContext* ctx, std::function<void(const std::string&)> status_sink)
    : node_(node)
    , ctx_(ctx)
    , status_sink_(std::move(status_sink)) {
    if (node_ != nullptr) {
        step_timeout_    = node_->declare_parameter<double>("step_timeout", step_timeout_);
        idel_hold_       = node_->declare_parameter<double>("idel_hold", idel_hold_);
        state_settle_    = node_->declare_parameter<double>("state_settle", state_settle_);
        settle_duration_ = node_->declare_parameter<double>("settle_duration", settle_duration_);
        box_move_tool_axis_ = node_->declare_parameter<bool>("box_move_tool_axis", box_move_tool_axis_);
        const std::string tool_axis = node_->declare_parameter<std::string>("tool_axis", "");
        if (!robot_msgs::tool_axis::parse(tool_axis, &tool_axis_)) {
            throw std::runtime_error(
                "tool_axis='" + tool_axis + "' 非法或缺失：臂型配置必须提供 "
                "plus_x/minus_x/plus_y/minus_y/plus_z/minus_z");
        }
        // joint_console 的兵底时长：步骤没写 duration 时才生效。
        console_default_duration_ = node_->declare_parameter<double>("console_default_duration", console_default_duration_);


        // 末端执行器开关量出口。话题名与缺陷文档中约定的 /tool_cmd 一致；
        // 用 transient_local 让晚启动的订阅者（例如实机侧硬件接口）也能拿到最近一次状态。
        tool_cmd_topic_ = node_->declare_parameter<std::string>("tool_cmd_topic", "tool_cmd");
        solve_ik_service_ = node_->declare_parameter<std::string>("solve_ik_service", solve_ik_service_);
    }
}

TaskExecutor::~TaskExecutor() = default;

std::vector<std::string> TaskExecutor::sequence_names() const {
    std::vector<std::string> names;
    names.reserve(config_.sequences.size());
    for (const auto& entry : config_.sequences) {
        names.push_back(entry.first);
    }
    return names;
}

bool TaskExecutor::load_config(const std::string& path, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (ctx_ == nullptr) {
        return fail("internal error: TaskExecutor requires a TaskContext");
    }
    if (node_ == nullptr) {
        return fail("internal error: TaskExecutor requires a node");
    }

    std::string steps_dir;
    try {
        steps_dir = ament_index_cpp::get_package_share_directory("tasks") + "/config/steps";
    } catch (const std::exception&) {
        steps_dir.clear();
    }
    loader_ = std::make_unique<TaskConfigLoader>(TaskConfigLoaderOptions{steps_dir, ctx_->options().joints});

    YAML::Node root;
    if (!loader_->read_file(path, &root, error)) {
        return false;
    }
    if (!loader_->load_globals(root, &config_, error)) {
        return false;
    }


    RCLCPP_INFO(
        node_->get_logger(), "executor: tool_axis=%s, box_move_tool_axis=%s",
        robot_msgs::tool_axis::name(tool_axis_), box_move_tool_axis_ ? "true" : "false");

    if (!build_components(error)) {
        return false;
    }
    if (!loader_->load_sequences(root, registry_, &config_, error)) {
        return false;
    }

    RCLCPP_INFO(
        node_->get_logger(), "loaded task config '%s': %zu point(s), %zu position(s), %zu sequence(s): %s",
        path.c_str(), config_.points.size(), config_.positions.size(), config_.sequences.size(),
        join(sequence_names()).c_str());
    return true;
}

bool TaskExecutor::build_components(std::string* error) {
    registry_ = StepRegistry{};
    const auto add = [this, error](std::unique_ptr<StepHandler> handler) {
        return registry_.add(std::move(handler), error);
    };

    clock_       = std::make_unique<RosTaskClock>(node_);
    state_waiter_ = std::make_unique<StateWaiter>(
        *ctx_, *clock_, StateWaiterConfig{step_timeout_, state_settle_});
    cartesian_reference_ = std::make_unique<CartesianReference>(*ctx_, ctx_->options().world_frame);
    joint_motion_        = std::make_unique<JointMotion>(*ctx_, *ctx_, *state_waiter_, *clock_, node_->get_logger());
    cart_motion_ = std::make_unique<CartMotion>(
        *ctx_, *ctx_, *state_waiter_, *clock_, *cartesian_reference_, node_->get_logger());

    PositionMotionConfig position_config;
    position_config.tool_axis          = tool_axis_;
    position_config.axis_tolerance_deg = config_.axis_tolerance_deg;
    position_motion_ = std::make_unique<PositionMotion>(
        *ctx_, *ctx_, *state_waiter_, *clock_, *cartesian_reference_, node_->get_logger(), position_config,
        status_sink_);

    BoxMotionConfig box_config;
    box_config.frame                    = config_.box_move.frame;
    box_config.tool_offset              = config_.box_move.tool_offset;
    box_config.target_timeout           = config_.box_move.target_timeout;
    box_config.max_age                  = config_.box_move.max_age;
    box_config.snapshot_drift_tolerance = config_.pregrasp.snapshot_drift_tolerance;
    box_config.box_move_tool_axis       = box_move_tool_axis_;
    box_config.tool_axis                = tool_axis_;
    box_target_store_                   = std::make_unique<BoxTargetStore>();
    box_motion_                         = std::make_unique<BoxMotion>(
        *ctx_, *ctx_, *position_motion_, *clock_, node_->get_clock(), node_->get_logger(), box_config,
        box_target_store_.get());

    pregrasp_target_resolver_ = std::make_unique<BoxTargetResolver>(
        *ctx_, *ctx_, *clock_, node_->get_clock(), node_->get_logger(),
        BoxTargetConfig{config_.box_move.max_age, config_.box_move.target_timeout});
    ik_client_ = std::make_unique<RosIkClient>(
        node_, solve_ik_service_, config_.pregrasp.service_wait_s, config_.pregrasp.request_timeout_s);
    pregrasp_planner_ = std::make_unique<PregraspPlanner>(*ik_client_, *clock_, node_->get_logger());

    timed_state_motion_ = std::make_unique<TimedStateMotion>(*state_waiter_, *clock_, node_->get_logger());
    tool_publisher_     = std::make_unique<ToolCommandPublisher>(*node_, tool_cmd_topic_);


    JointConsoleConfig console_config;
    console_config.joint_names      = ctx_->options().joints;
    console_config.joint_min        = config_.joint_limits.min;
    console_config.joint_max        = config_.joint_limits.max;
    console_config.max_step_rad     = config_.joint_limits.max_step_rad;
    console_config.default_duration = console_default_duration_;
    console_config.state_settle     = state_settle_;
    console_config.settle_duration  = settle_duration_;
    joint_console_motion_           = std::make_unique<JointConsoleMotion>(
        *ctx_, *ctx_, *ctx_, *state_waiter_, *clock_, console_config, node_->get_logger());

    const JointConsoleConfig ui_config = console_config;
    auto ui_factory = [ui_config](double default_duration) -> std::unique_ptr<IConsoleInput> {
        return create_qt_console_input(ui_config.joint_names, ui_config.joint_min, ui_config.joint_max,
                                       ui_config.max_step_rad, default_duration);
    };

    if (!add(std::make_unique<WaitHandler>(*clock_))) {
        return false;
    }
    if (!add(std::make_unique<IdelHandler>(
            *ctx_, *clock_, IdelHandlerConfig{state_settle_, idel_hold_, step_timeout_}))) {
        return false;
    }
    if (!add(std::make_unique<ResetHandler>(*state_waiter_))) {
        return false;
    }
    if (!add(std::make_unique<JointMoveHandler>(*joint_motion_, config_))) {
        return false;
    }
    if (!add(std::make_unique<JointWaypointsHandler>(*joint_motion_, config_))) {
        return false;
    }
    if (!add(std::make_unique<JointConsoleHandler>(
            *joint_console_motion_, nullptr, std::move(ui_factory), [this] { used_ui_ = true; }))) {
        return false;
    }
    if (!add(std::make_unique<TaskSpaceMoveHandler>("cart_move", "cart_traj", *cart_motion_))) {
        return false;
    }
    if (!add(std::make_unique<TaskSpaceMoveHandler>("admittance_move", "admittance", *cart_motion_))) {
        return false;
    }
    if (!add(std::make_unique<CartWaypointsHandler>(*cart_motion_))) {
        return false;
    }
    if (!add(std::make_unique<PosMoveHandler>(*position_motion_, config_))) {
        return false;
    }
    if (!add(std::make_unique<BoxMoveHandler>(*box_motion_, config_))) {
        return false;
    }
    if (!add(std::make_unique<BoxPregraspHandler>(
            *pregrasp_target_resolver_, *box_target_store_, *pregrasp_planner_, *joint_motion_, *ctx_, *ctx_,
            config_, box_move_tool_axis_, tool_axis_, node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<ToolHandler>(*tool_publisher_, config_.tool, node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<TeachHandler>(*timed_state_motion_))) {
        return false;
    }
    if (!add(std::make_unique<MeasureHandler>(*timed_state_motion_))) {
        return false;
    }
    return true;
}

void TaskExecutor::fall_back_to_idel() {
    if (ctx_->set_exp_state(kIdleState)) {
        RCLCPP_INFO(node_->get_logger(), "arm_controller switched back to idel after the failure");
    } else {
        RCLCPP_ERROR(node_->get_logger(), "failed to switch arm_controller back to idel");
    }
}

bool TaskExecutor::run_step(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    StepHandler* handler = registry_.find(step.type);
    if (handler == nullptr) {
        return fail("step type '" + step.type + "' is not implemented yet");
    }
    const StepResult result = handler->run(step);
    if (!result.ok) {
        return fail(result.message);
    }
    return true;
}

bool TaskExecutor::run_sequence(const std::string& name) {
    const auto sequence = config_.sequences.find(name);
    if (sequence == config_.sequences.end()) {
        RCLCPP_ERROR(node_->get_logger(), "unknown sequence '%s'; available sequences: %s", name.c_str(), join(sequence_names()).c_str());
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "running sequence '%s' (%zu steps)", name.c_str(), sequence->second.size());

    for (std::size_t i = 0; i < sequence->second.size(); ++i) {
        const Step& step          = sequence->second[i];
        const StepDescriptor spec = registry_.descriptor(step.type);

        // 控制器侧「只能 idel 进出」的约束由步骤类型属性驱动，不是硬编码名单。
        if (spec.requires_idel && !ctx_->require_controller_idel(step.type)) {
            RCLCPP_ERROR(
                node_->get_logger(), "%s: arm_controller is not in idel before a %s step", locate(name, i, step).c_str(),
                step.type.c_str());
            fall_back_to_idel();
            return false;
        }

        RCLCPP_INFO(node_->get_logger(), "%s: running", locate(name, i, step).c_str());

        std::string error;
        if (!run_step(step, &error)) {
            RCLCPP_ERROR(node_->get_logger(), "%s: %s", locate(name, i, step).c_str(), error.c_str());
            fall_back_to_idel();
            return false;
        }
    }

    RCLCPP_INFO(node_->get_logger(), "sequence '%s' finished", name.c_str());
    return true;
}
