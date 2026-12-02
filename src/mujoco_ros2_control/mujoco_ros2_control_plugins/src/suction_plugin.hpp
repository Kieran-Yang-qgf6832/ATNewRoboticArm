// Copyright 2026
//
// Licensed under the Apache License, Version 2.0 (the "License");
// you may not use this file except in compliance with the License.
// You may obtain a copy of the License at
//
//     http://www.apache.org/licenses/LICENSE-2.0
//
// Unless required by applicable law or agreed to in writing, software
// distributed under the License is distributed on an "AS IS" BASIS,
// WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
// See the License for the specific language governing permissions and
// limitations under the License.

#ifndef MUJOCO_ROS2_CONTROL_PLUGINS__SUCTION_PLUGIN_HPP_
#define MUJOCO_ROS2_CONTROL_PLUGINS__SUCTION_PLUGIN_HPP_

#include <mutex>
#include <string>

#include <rclcpp/rclcpp.hpp>
#include <std_msgs/msg/bool.hpp>

#include "mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp"

namespace mujoco_ros2_control_plugins
{

/**
 * @brief 仿真吸盘：订阅 tool_cmd (std_msgs/Bool)，在物理步前切换预置 weld 的
 *        eq_active，接合瞬间按 body1/body2 当前相对位姿写入 eq_data。
 *
 * MJCF 必须预置一个 <weld active="false">，其 body1/body2 由参数指定。
 * 因为插件 init() 拿到的是 const mjModel*，而 eq_data 存在 mjModel 里，
 * 本插件在接合瞬间用 const_cast 写入 model->eq_data（MuJoCo 本身允许，
 * 只是插件 API 用 const 表达"通常不该改"的约定）。
 *
 * 配置参数（在 "mujoco_plugins.<instance_name>." 下）：
 *   equality_name (string, required) - MJCF 里 weld 的名字
 *   tool_cmd_topic (string, default "tool_cmd") - 吸盘开关话题
 *   body1 (string, optional) - weld 的 body1，仅用于日志/校验；默认取 model
 *   body2 (string, optional) - weld 的 body2，仅用于日志/校验；默认取 model
 */
class SuctionPlugin : public MuJoCoROS2ControlPluginBase
{
public:
  SuctionPlugin() = default;
  ~SuctionPlugin() override = default;

  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override;
  void pre_step(mjData* data) override;
  void on_reset(mjData* data) override;
  void cleanup() override;

private:
  void toolCallback(const std_msgs::msg::Bool& msg);

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_{rclcpp::get_logger("SuctionPlugin")};
  rclcpp::Subscription<std_msgs::msg::Bool>::SharedPtr tool_sub_;
  mjModel* model_{nullptr};  // const_cast from init(), only eq_data is ever written
  int eq_id_{-1};

  std::mutex cmd_mutex_;
  bool latest_cmd_{false};
  bool cached_cmd_{false};
};

}  // namespace mujoco_ros2_control_plugins

#endif  // MUJOCO_ROS2_CONTROL_PLUGINS__SUCTION_PLUGIN_HPP_
