#include "task_manager/task_manager.hpp"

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

#include "steps/common/box_motion.hpp"
#include "modules/box_target.hpp"
#include "steps/common/cart_motion.hpp"
#include "steps/common/clock.hpp"
#include "task_manager/task_config_loader.hpp"
#include "adapters/controller/tool_command_publisher.hpp"
#include "adapters/controller/detection_mode_client.hpp"
#include "ui/joint_console/console_input_factory.hpp"
#include "adapters/controller/ik_client.hpp"
#include "steps/common/joint_console_motion.hpp"
#include "modules/pregrasp_planner.hpp"
#include "steps/common/joint_motion.hpp"
#include "modules/motion_common.hpp"
#include "steps/common/position_motion.hpp"
#include "steps/box_move/box_move_handler.hpp"
#include "steps/box_pregrasp/box_pregrasp_handler.hpp"
#include "steps/box_look/box_look_handler.hpp"
#include "steps/vision/vision_handler.hpp"
#include "steps/vision_mode/vision_mode_handler.hpp"
#include "steps/stack_pick/stack_pick_handler.hpp"
#include "steps/stack_place/stack_place_handler.hpp"
#include "steps/cart_move/task_space_move_handler.hpp"
#include "steps/cart_waypoints/cart_waypoints_handler.hpp"
#include "steps/handover_select/handover_select_handler.hpp"
#include "steps/idel/idel_handler.hpp"
#include "steps/joint_console/joint_console_handler.hpp"
#include "steps/joint_move/joint_move_handler.hpp"
#include "steps/joint_waypoints/joint_waypoints_handler.hpp"
#include "steps/measure/measure_handler.hpp"
#include "steps/place_back/place_back_handler.hpp"
#include "steps/pos_move/pos_move_handler.hpp"
#include "steps/reset/reset_handler.hpp"
#include "steps/teach/teach_handler.hpp"
#include "steps/tool/tool_handler.hpp"
#include "steps/wait/wait_handler.hpp"
#include "steps/common/timed_state_motion.hpp"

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

TaskManager::TaskManager(const rclcpp::Node::SharedPtr& node, TaskContext* ctx,
                           std::function<void(const std::string&)> status_sink,
                           IConsoleInputFactory* console_input_factory)
    : node_(node)
    , ctx_(ctx)
    , console_input_factory_(console_input_factory)
    , status_sink_(std::move(status_sink)) {
    if (node_ != nullptr && ctx_ != nullptr) {
        payload_client_ = std::make_unique<rclcpp::SyncParametersClient>(node_, ctx_->options().controller_node);
    }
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
        debug_axis_tolerance_deg_ = node_->declare_parameter<double>("debug_axis_tolerance_deg", 0.0);
        debug_box_tolerance_ = node_->declare_parameter<double>("debug_box_tolerance", 0.0);
    }
}

TaskManager::~TaskManager() = default;

std::vector<std::string> TaskManager::task_names() const {
    std::vector<std::string> names;
    names.reserve(config_.tasks.size());
    for (const auto& entry : config_.tasks) {
        names.push_back(entry.first);
    }
    return names;
}

bool TaskManager::load_config(const std::string& path, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (ctx_ == nullptr) {
        return fail("internal error: TaskManager requires a TaskContext");
    }
    if (node_ == nullptr) {
        return fail("internal error: TaskManager requires a node");
    }

    std::string steps_dir;
    try {
        steps_dir = ament_index_cpp::get_package_share_directory("tasks") + "/config/steps";
    } catch (const std::exception&) {
        steps_dir.clear();
    }
    TaskConfigLoaderOptions loader_options;
    loader_options.steps_dir                  = steps_dir;
    loader_options.joints                     = ctx_->options().joints;
    loader_options.debug_axis_tolerance_deg   = debug_axis_tolerance_deg_;
    loader_options.debug_box_tolerance        = debug_box_tolerance_;
    loader_ = std::make_unique<TaskConfigLoader>(std::move(loader_options));

    if (!loader_->load_entry_globals(path, &config_, error)) {
        return false;
    }
    if (debug_axis_tolerance_deg_ > 0.0) {
        RCLCPP_WARN(
            node_->get_logger(),
            "diagnostic override: axis_tolerance_deg=%.2f (bypasses the %.2f deg safety limit; "
            "do not use this as a task default)",
            debug_axis_tolerance_deg_, 10.0);
        if (status_sink_) {
            status_sink_("sequence:warning: diagnostic axis_tolerance_deg override is active");
        }
    }
    if (debug_box_tolerance_ > 0.0) {
        RCLCPP_WARN(
            node_->get_logger(),
            "diagnostic override: box_move tolerance=%.4f m (bypasses the 0.10 m safety limit; "
            "do not use this as a task default)",
            debug_box_tolerance_);
        if (status_sink_) {
            status_sink_("sequence:warning: diagnostic box_move tolerance override is active");
        }
    }

    RCLCPP_INFO(
        node_->get_logger(), "executor: tool_axis=%s, box_move_tool_axis=%s",
        robot_msgs::tool_axis::name(tool_axis_), box_move_tool_axis_ ? "true" : "false");

    if (!build_components(error)) {
        return false;
    }
    if (!loader_->load_tasks(path, registry_, &config_, error)) {
        return false;
    }

    RCLCPP_INFO(
        node_->get_logger(), "loaded task entry '%s': %zu task(s): %s",
        path.c_str(), config_.tasks.size(), join(task_names()).c_str());
    return true;
}

bool TaskManager::build_components(std::string* error) {
    registry_ = StepRegistry{};
    const auto add = [this, error](std::unique_ptr<StepHandler> handler) {
        return registry_.add(std::move(handler), error);
    };

    clock_       = std::make_unique<RosTaskClock>(node_);
    state_waiter_ = std::make_unique<StateWaiter>(
        ctx_->controller(), *clock_, StateWaiterConfig{step_timeout_, state_settle_});
    cartesian_reference_ = std::make_unique<CartesianReference>(ctx_->frames(), ctx_->options().world_frame);
    joint_motion_ = std::make_unique<JointMotion>(
        ctx_->joints(), ctx_->trajectory(), *state_waiter_, *clock_, node_->get_logger());
    cart_motion_ = std::make_unique<CartMotion>(
        ctx_->frames(), ctx_->trajectory(), *state_waiter_, *clock_, *cartesian_reference_, node_->get_logger());

    PositionMotionConfig position_config;
    position_config.tool_axis          = tool_axis_;
    position_config.axis_tolerance_deg = config_.axis_tolerance_deg;
    position_motion_ = std::make_unique<PositionMotion>(
        ctx_->frames(), ctx_->trajectory(), *state_waiter_, *clock_, *cartesian_reference_, node_->get_logger(),
        position_config, status_sink_);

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
        ctx_->target_faces(), ctx_->frames(), *position_motion_, *clock_, node_->get_clock(), node_->get_logger(),
        box_config, box_target_store_.get());

    pregrasp_target_resolver_ = std::make_unique<BoxTargetResolver>(
        ctx_->target_faces(), ctx_->frames(), *clock_, node_->get_clock(), node_->get_logger(),
        BoxTargetConfig{config_.box_move.max_age, config_.box_move.target_timeout});
    ik_client_ = std::make_unique<RosIkClient>(
        node_, solve_ik_service_, config_.pregrasp.service_wait_s, config_.pregrasp.request_timeout_s);
    pregrasp_planner_ = std::make_unique<PregraspPlanner>(*ik_client_, *clock_, node_->get_logger());

    timed_state_motion_ = std::make_unique<TimedStateMotion>(*state_waiter_, *clock_, node_->get_logger());
    tool_publisher_     = std::make_unique<ToolCommandPublisher>(node_, tool_cmd_topic_);
    detection_mode_client_ = std::make_unique<DetectionModeClient>(
        node_, ctx_->options().detection_mode_service, 5.0, 1.0);


    JointConsoleConfig console_config;
    console_config.joint_names      = ctx_->options().joints;
    console_config.joint_min        = config_.joint_limits.min;
    console_config.joint_max        = config_.joint_limits.max;
    console_config.max_step_rad     = config_.joint_limits.max_step_rad;
    console_config.default_duration = console_default_duration_;
    console_config.state_settle     = state_settle_;
    console_config.settle_duration  = settle_duration_;
    joint_console_motion_           = std::make_unique<JointConsoleMotion>(
        ctx_->controller(), ctx_->joints(), ctx_->trajectory(), *state_waiter_, *clock_, console_config,
        node_->get_logger());

    if (console_input_factory_ == nullptr) {
        *error = "internal error: TaskManager requires a console input factory";
        return false;
    }

    if (!add(std::make_unique<WaitHandler>(*clock_))) {
        return false;
    }
    if (!add(std::make_unique<IdelHandler>(
            ctx_->controller(), *clock_, IdelHandlerConfig{state_settle_, idel_hold_, step_timeout_}))) {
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
            *joint_console_motion_, *console_input_factory_, [this] { used_ui_ = true; }))) {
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
    if (!add(std::make_unique<BoxMoveHandler>(*box_motion_, config_, *ctx_))) {
        return false;
    }
    if (!add(std::make_unique<BoxPregraspHandler>(
            *pregrasp_target_resolver_, *box_target_store_, *pregrasp_planner_, *joint_motion_, ctx_->joints(),
            ctx_->frames(), config_, box_move_tool_axis_, tool_axis_, *ctx_, node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<BoxLookHandler>(
            *pregrasp_target_resolver_, *box_target_store_, config_, *ctx_, node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<VisionHandler>(
            ctx_->target_faces(), *clock_, *detection_mode_client_, *box_target_store_, node_->get_logger(),
            robot_msgs::contracts::kTargetFaceGroundTopic, robot_msgs::contracts::kTargetFaceBigTopTopic,
            robot_msgs::contracts::kTargetFaceBigTopic))) {
        return false;
    }
    if (!add(std::make_unique<VisionModeHandler>(
            *detection_mode_client_, *box_target_store_, *ctx_, node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<StackPickHandler>(
            *ctx_, *box_target_store_, *joint_motion_, *cart_motion_, *tool_publisher_, config_,
            *clock_,
            [this](const PayloadSpec& payload, std::string* payload_error) {
                return apply_payload_to_controller(payload, payload_error);
            },
            node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<StackPlaceHandler>(
            *ctx_, *box_motion_, *cart_motion_, *tool_publisher_, *box_target_store_, config_,
            *clock_,
            [this](std::string* payload_error) {
                return clear_payload_in_controller(payload_error);
            },
            node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<HandoverSelectHandler>(
            *ctx_, console_input_factory_, *clock_, node_->get_logger()))) {
        return false;
    }
    if (!add(std::make_unique<PlaceBackHandler>(
            *ctx_, *joint_motion_, *cart_motion_, *tool_publisher_, config_, *clock_, node_->get_logger()))) {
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

void TaskManager::fall_back_to_idel() {
    if (ctx_->controller().set_exp_state(kIdleState)) {
        RCLCPP_INFO(node_->get_logger(), "arm_controller switched back to idel after the failure");
    } else {
        RCLCPP_ERROR(node_->get_logger(), "failed to switch arm_controller back to idel");
    }
}

bool TaskManager::apply_payload_to_controller(const PayloadSpec& payload, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (!payload.valid) {
        return fail("cannot apply an empty payload");
    }
    if (!payload_client_) {
        return fail("payload parameter client is unavailable");
    }
    if (!payload_client_->wait_for_service(std::chrono::seconds(1))) {
        return fail("timed out waiting for /arm_controller parameter service");
    }
    const std::vector<double> values = {
        payload.mass, payload.size[0], payload.size[1], payload.size[2],
        payload.offset[0], payload.offset[1], payload.offset[2], payload.yaw};
    const auto results = payload_client_->set_parameters(
        {rclcpp::Parameter("payload", values)}, std::chrono::seconds(1));
    if (results.size() != 1 || !results.front().successful) {
        return fail("controller rejected payload: "
                    + (results.empty() ? std::string("no result") : results.front().reason));
    }
    RCLCPP_INFO(
        node_->get_logger(), "payload -> mass=%.3f kg size=[%.3f %.3f %.3f] offset=[%.3f %.3f %.3f] yaw=%.3f",
        payload.mass, payload.size[0], payload.size[1], payload.size[2], payload.offset[0],
        payload.offset[1], payload.offset[2], payload.yaw);
    return true;
}

bool TaskManager::clear_payload_in_controller(std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (!payload_client_) {
        return fail("payload parameter client is unavailable");
    }
    if (!payload_client_->wait_for_service(std::chrono::seconds(1))) {
        return fail("timed out waiting for /arm_controller parameter service");
    }
    const std::vector<double> empty;
    const auto results = payload_client_->set_parameters(
        {rclcpp::Parameter("payload", empty)}, std::chrono::seconds(1));
    if (results.size() != 1 || !results.front().successful) {
        return fail("controller rejected clearing payload: "
                    + (results.empty() ? std::string("no result") : results.front().reason));
    }
    RCLCPP_INFO(node_->get_logger(), "payload -> cleared");
    return true;
}

void TaskManager::clear_payload_best_effort() {
    ctx_->clear_payload();
    std::string error;
    if (!clear_payload_in_controller(&error)) {
        RCLCPP_WARN(node_->get_logger(), "failed to clear controller payload: %s", error.c_str());
    }
}

bool TaskManager::run_step(const Step& step, std::string* error) {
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

    const bool is_tool = step.type == "tool";
    const bool tool_on = is_tool && (step.action == config_.tool.on || step.action == "on");
    const bool tool_off = is_tool && (step.action == config_.tool.off || step.action == "off");

    if (!is_tool && step.has_payload) {
        if (!apply_payload_to_controller(step.payload, error)) {
            return false;
        }
        ctx_->set_payload(step.payload);
    }

    const StepResult result = handler->run(step);
    if (!result.ok) {
        return fail(result.message);
    }

    if (tool_on) {
        const PayloadSpec payload = step.has_payload ? step.payload : ctx_->payload();
        if (!payload.valid) {
            return fail("tool '" + step.action + "' requires a payload before grasping");
        }
        if (!apply_payload_to_controller(payload, error)) {
            return false;
        }
        ctx_->set_payload(payload);
    } else if (tool_off) {
        if (!clear_payload_in_controller(error)) {
            return false;
        }
        ctx_->clear_payload();
    }
    return true;
}

TaskManager::StepListOutcome TaskManager::run_step_list(const std::string& task_name,
                                                          const std::vector<Step>& steps,
                                                          const std::string& until_flag,
                                                          std::string* error) {
    for (std::size_t i = 0; i < steps.size(); ++i) {
        const Step& step          = steps[i];
        const StepDescriptor spec = registry_.descriptor(step.type);

        // 控制器侧「只能 idel 进出」的约束由步骤类型属性驱动，不是硬编码名单。
        if (spec.requires_idel && !ctx_->require_controller_idel(step.type)) {
            if (error != nullptr) {
                *error = locate(task_name, i, step) + ": arm_controller is not in idel before a " + step.type
                         + " step";
            }
            return StepListOutcome::kFailed;
        }

        RCLCPP_INFO(node_->get_logger(), "%s: running", locate(task_name, i, step).c_str());

        std::string step_error;
        if (!run_step(step, &step_error)) {
            if (error != nullptr) {
                *error = locate(task_name, i, step) + ": " + step_error;
            }
            return StepListOutcome::kFailed;
        }

        if (!until_flag.empty() && ctx_->get_bool(until_flag, false)) {
            RCLCPP_INFO(
                node_->get_logger(), "%s: loop flag '%s' set after step #%zu; stopping",
                task_name.c_str(), until_flag.c_str(), i + 1);
            return StepListOutcome::kStopped;
        }
    }
    return StepListOutcome::kCompleted;
}

bool TaskManager::run_task(const std::string& name) {
    const auto task = config_.tasks.find(name);
    if (task == config_.tasks.end()) {
        RCLCPP_ERROR(node_->get_logger(), "unknown task '%s'; available tasks: %s", name.c_str(), join(task_names()).c_str());
        return false;
    }

    const TaskDefinition& definition = task->second;
    RCLCPP_INFO(
        node_->get_logger(), "running task '%s' (%zu steps%s)", name.c_str(), definition.steps.size(),
        definition.loop.until_flag.empty() ? "" : ", loop enabled");

    TaskParams params;
    params.name        = definition.name;
    params.description = definition.description;
    ctx_->reset_for_task(params, definition.targets);
    if (box_target_store_) {
        box_target_store_->clear();
    }

    std::string payload_error;
    if (!clear_payload_in_controller(&payload_error)) {
        RCLCPP_ERROR(
            node_->get_logger(), "task '%s' cannot start: failed to clear payload: %s", name.c_str(),
            payload_error.c_str());
        return false;
    }
    ctx_->clear_payload();

    if (definition.loop.until_flag.empty()) {
        std::string error;
        if (run_step_list(name, definition.steps, "", &error) == StepListOutcome::kFailed) {
            RCLCPP_ERROR(node_->get_logger(), "%s", error.c_str());
            clear_payload_best_effort();
            fall_back_to_idel();
            return false;
        }
        if (!definition.post_steps.empty()) {
            std::string post_error;
            if (run_step_list(name + " (post)", definition.post_steps, "", &post_error)
                == StepListOutcome::kFailed) {
                RCLCPP_ERROR(node_->get_logger(), "%s", post_error.c_str());
                clear_payload_best_effort();
                fall_back_to_idel();
                return false;
            }
        }
        clear_payload_best_effort();
        RCLCPP_INFO(node_->get_logger(), "task '%s' finished", name.c_str());
        return true;
    }

    std::size_t success_count = 0;
    std::size_t failure_count = 0;
    bool stopped = false;
    while (rclcpp::ok()) {
        std::string iteration_error;
        const StepListOutcome outcome =
            run_step_list(name, definition.steps, definition.loop.until_flag, &iteration_error);
        if (outcome == StepListOutcome::kStopped) {
            stopped = true;
            break;
        }
        if (outcome == StepListOutcome::kFailed) {
            ++failure_count;
            RCLCPP_ERROR(node_->get_logger(), "%s", iteration_error.c_str());
            if (!definition.loop.continue_on_error) {
                clear_payload_best_effort();
                fall_back_to_idel();
                return false;
            }
            if (!definition.loop.recovery_steps.empty()) {
                std::string recovery_error;
                const StepListOutcome recovery =
                    run_step_list(name + " (recovery)", definition.loop.recovery_steps, "", &recovery_error);
                if (recovery == StepListOutcome::kFailed) {
                    RCLCPP_ERROR(node_->get_logger(), "recovery failed: %s", recovery_error.c_str());
                    clear_payload_best_effort();
                    fall_back_to_idel();
                    return false;
                }
            }
            clear_payload_best_effort();
            RCLCPP_WARN(
                node_->get_logger(), "task '%s' iteration failed; continuing after recovery", name.c_str());
            continue;
        }
        ++success_count;
    }

    if (stopped && !definition.post_steps.empty()) {
        std::string post_error;
        if (run_step_list(name + " (post)", definition.post_steps, "", &post_error)
            == StepListOutcome::kFailed) {
            RCLCPP_ERROR(node_->get_logger(), "%s", post_error.c_str());
            clear_payload_best_effort();
            fall_back_to_idel();
            return false;
        }
    }

    RCLCPP_INFO(
        node_->get_logger(), "task '%s' loop finished: %zu success, %zu failure", name.c_str(), success_count,
        failure_count);
    clear_payload_best_effort();
    return true;
}
