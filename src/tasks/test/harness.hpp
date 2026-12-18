/**
 * @file harness.hpp
 * @brief handler 单测共享的配置与组件装配
 */

#pragma once

#include <memory>
#include <vector>

#include <rclcpp/clock.hpp>
#include <rclcpp/logging.hpp>
#include <robot_msgs/tool_axis.hpp>

#include "context/task_context.hpp"
#include "steps/common/box_motion.hpp"
#include "modules/box_target.hpp"
#include "steps/common/cart_motion.hpp"
#include "task_manager/task_config.hpp"
#include "steps/common/joint_motion.hpp"
#include "modules/motion_common.hpp"
#include "steps/common/position_motion.hpp"
#include "modules/pregrasp_planner.hpp"
#include "steps/box_move/box_move_handler.hpp"
#include "steps/box_pregrasp/box_pregrasp_handler.hpp"
#include "steps/box_look/box_look_handler.hpp"
#include "steps/cart_move/task_space_move_handler.hpp"
#include "steps/cart_waypoints/cart_waypoints_handler.hpp"
#include "steps/handover_select/handover_select_handler.hpp"
#include "steps/idel/idel_handler.hpp"
#include "steps/joint_move/joint_move_handler.hpp"
#include "steps/joint_waypoints/joint_waypoints_handler.hpp"
#include "steps/measure/measure_handler.hpp"
#include "steps/place_back/place_back_handler.hpp"
#include "steps/pos_move/pos_move_handler.hpp"
#include "steps/reset/reset_handler.hpp"
#include "steps/teach/teach_handler.hpp"
#include "steps/tool/tool_handler.hpp"
#include "steps/vision/vision_handler.hpp"
#include "steps/wait/wait_handler.hpp"
#include "steps/common/timed_state_motion.hpp"

#include "fakes.hpp"

inline Step make_step(const std::string& type) {
    Step step;
    step.type = type;
    return step;
}

inline TaskConfig make_config() {
    TaskConfig config;
    config.joint_count = 5;

    config.max_drift_deg      = 10.0;
    config.axis_tolerance_deg = 5.0;
    config.box_move.frame          = "target_face";
    config.box_move.tool_offset    = 0.039;
    config.box_move.target_timeout = 0.2;
    config.box_move.max_age        = 5.0;
    config.joint_limits.max_step_rad = 0.5;
    config.joint_limits.min.assign(5, -2.0);
    config.joint_limits.max.assign(5, 2.0);
    config.tool.name = "tool";
    config.tool.on   = "suck";
    config.tool.off  = "release";
    return config;
}

struct Harness {
    TaskConfig config = make_config();

    FakeClock clock;
    FakeController controller;
    FakeTrajectory trajectory;
    FakeFrames frames;
    FakeTargetFaces targets;
    FakeToolSink tool_sink;
    FakeConsoleInputFactory console_input_factory;
    rclcpp::Clock::SharedPtr ros_clock = std::make_shared<rclcpp::Clock>(RCL_SYSTEM_TIME);
    rclcpp::Logger logger = rclcpp::get_logger("tasks_test");

    StateWaiter states{controller, clock, StateWaiterConfig{1.0, 0.1}};
    TaskContext context{TaskContext::Options{}, controller, controller, trajectory, frames, targets};
    CartesianReference reference{frames, "world"};
    JointMotion joint_motion{controller, trajectory, states, clock, logger};
    CartMotion cart_motion{frames, trajectory, states, clock, reference, logger};
    PositionMotion position_motion{frames, trajectory, states, clock, reference, logger,
                                  PositionMotionConfig{robot_msgs::tool_axis::ToolAxis::PlusZ,
                                                       config.axis_tolerance_deg},
                                  {}};
    BoxTargetStore target_store;
    BoxMotion box_motion{targets, frames, position_motion, clock, ros_clock, logger,
                         BoxMotionConfig{config.box_move.frame, config.box_move.tool_offset,
                                         config.box_move.target_timeout, config.box_move.max_age,
                                         config.pregrasp.snapshot_drift_tolerance, false,
                                         robot_msgs::tool_axis::ToolAxis::PlusZ, false},
                         &target_store};
    TimedStateMotion timed_state{states, clock, logger};

    FakeIkClient ik_client;
    BoxTargetResolver target_resolver{targets, frames, clock, ros_clock, logger,
                                      BoxTargetConfig{config.box_move.max_age, config.box_move.target_timeout, false}};
    PregraspPlanner pregrasp_planner{ik_client, clock, logger};

    WaitHandler wait{clock};
    IdelHandler idel{controller, clock, IdelHandlerConfig{0.1, 0.1, 1.0}};
    ResetHandler reset{states};
    JointMoveHandler joint_move{joint_motion, config};
    JointWaypointsHandler joint_waypoints{joint_motion, config};
    TaskSpaceMoveHandler cart_move{"cart_move", "cart_traj", cart_motion};
    TaskSpaceMoveHandler admittance_move{"admittance_move", "admittance", cart_motion};
    CartWaypointsHandler cart_waypoints{cart_motion};
    PosMoveHandler pos_move{position_motion, config};
    BoxMoveHandler box_move{box_motion, config, context};
    BoxPregraspHandler box_pregrasp{target_resolver, target_store, pregrasp_planner, joint_motion, controller, frames,
                                    config, true, robot_msgs::tool_axis::ToolAxis::PlusZ, context, logger};
    BoxLookHandler box_look{target_resolver, target_store, config, context, logger};
    FakeDetectionModeClient detection_mode_client;
    VisionHandler vision{targets, clock, detection_mode_client, target_store, logger,
                         "target_face_ground", "target_face_big_top", "target_face_big"};
    HandoverSelectHandler handover_select{context, &console_input_factory, clock, logger};
    PlaceBackHandler place_back{context, joint_motion, cart_motion, tool_sink, config, clock, logger};
    ToolHandler tool_handler{tool_sink, config.tool, logger};
    TeachHandler teach{timed_state};
    MeasureHandler measure{timed_state};
};