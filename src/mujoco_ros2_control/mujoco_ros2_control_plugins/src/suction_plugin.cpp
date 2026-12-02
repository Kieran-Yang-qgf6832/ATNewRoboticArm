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

#include "suction_plugin.hpp"

#include <cmath>
#include <mutex>
#include <string>

#include <pluginlib/class_list_macros.hpp>

namespace mujoco_ros2_control_plugins
{

namespace
{

std::string namespacedParamName(const rclcpp::Node::SharedPtr& node, const std::string& name)
{
  const std::string sub_ns = node->get_sub_namespace();
  return sub_ns.empty() ? name : ("mujoco_plugins." + sub_ns + "." + name);
}

template <typename T>
T declareOrGetParameter(const rclcpp::Node::SharedPtr& node, const std::string& name, const T& default_value)
{
  const std::string full_name = namespacedParamName(node, name);
  if (!node->has_parameter(full_name))
  {
    node->declare_parameter(full_name, default_value);
  }
  return node->get_parameter(full_name).get_value<T>();
}

void quatConjugate(const mjtNum q[4], mjtNum out[4])
{
  out[0] = q[0];
  out[1] = -q[1];
  out[2] = -q[2];
  out[3] = -q[3];
}

void quatMultiply(const mjtNum a[4], const mjtNum b[4], mjtNum out[4])
{
  out[0] = a[0] * b[0] - a[1] * b[1] - a[2] * b[2] - a[3] * b[3];
  out[1] = a[0] * b[1] + a[1] * b[0] + a[2] * b[3] - a[3] * b[2];
  out[2] = a[0] * b[2] - a[1] * b[3] + a[2] * b[0] + a[3] * b[1];
  out[3] = a[0] * b[3] + a[1] * b[2] - a[2] * b[1] + a[3] * b[0];
}

void quatRotateVec(const mjtNum q[4], const mjtNum v[3], mjtNum out[3])
{
  // out = q * (0,v) * q^-1：标准叉积形式，避免临时分配。
  const mjtNum ux = q[1], uy = q[2], uz = q[3];
  const mjtNum cx = uy * v[2] - uz * v[1];
  const mjtNum cy = uz * v[0] - ux * v[2];
  const mjtNum cz = ux * v[1] - uy * v[0];
  const mjtNum ccx = uy * cz - uz * cy;
  const mjtNum ccy = uz * cx - ux * cz;
  const mjtNum ccz = ux * cy - uy * cx;
  out[0] = v[0] + 2.0 * (q[0] * cx + ccx);
  out[1] = v[1] + 2.0 * (q[0] * cy + ccy);
  out[2] = v[2] + 2.0 * (q[0] * cz + ccz);
}

}  // namespace

bool SuctionPlugin::init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* /*data*/)
{
  node_ = node;
  logger_ = node_->get_logger().get_child(node->get_sub_namespace());

  const std::string equality_name = declareOrGetParameter<std::string>(node_, "equality_name", "");
  if (equality_name.empty())
  {
    RCLCPP_ERROR(logger_, "SuctionPlugin requires the 'equality_name' parameter (MJCF weld name).");
    return false;
  }

  // eq_data lives in mjModel; the plugin API passes const by convention, but MuJoCo
  // itself allows writing eq_data to re-target an equality at runtime.
  model_ = const_cast<mjModel*>(model);
  eq_id_ = mj_name2id(model_, mjOBJ_EQUALITY, equality_name.c_str());
  if (eq_id_ < 0)
  {
    RCLCPP_ERROR(logger_, "Equality '%s' not found in MuJoCo model.", equality_name.c_str());
    return false;
  }
  if (model_->eq_type[eq_id_] != mjEQ_WELD)
  {
    RCLCPP_ERROR(logger_, "Equality '%s' is not a weld (type=%d).", equality_name.c_str(),
                 static_cast<int>(model_->eq_type[eq_id_]));
    return false;
  }

  const std::string tool_topic = declareOrGetParameter<std::string>(node_, "tool_cmd_topic", "tool_cmd");
  tool_sub_ = node_->create_subscription<std_msgs::msg::Bool>(
      tool_topic, rclcpp::QoS(10).transient_local(),
      [this](const std_msgs::msg::Bool& msg) { toolCallback(msg); });

  RCLCPP_INFO(logger_, "SuctionPlugin ready: weld='%s' (eq_id=%d), topic='%s'",
              equality_name.c_str(), eq_id_, tool_topic.c_str());
  return true;
}

void SuctionPlugin::toolCallback(const std_msgs::msg::Bool& msg)
{
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    latest_cmd_ = msg.data;
  }
  RCLCPP_INFO(logger_, "tool_cmd -> %s", msg.data ? "ON (suck)" : "OFF (release)");
}

void SuctionPlugin::pre_step(mjData* data)
{
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    cached_cmd_ = latest_cmd_;
  }

  if (eq_id_ < 0 || model_ == nullptr)
  {
    return;
  }

  const bool active = data->eq_active[eq_id_] != 0;

  if (cached_cmd_ && !active)
  {
    //接合瞬间：按 body1/body2 当前相对位姿写 eq_data，再激活 weld。
    const int b1 = model_->eq_obj1id[eq_id_];
    const int b2 = model_->eq_obj2id[eq_id_];
    if (b1 < 0 || b2 < 0)
    {
      RCLCPP_WARN(logger_, "weld has invalid body ids (%d, %d); cannot attach", b1, b2);
      return;
    }

    const mjtNum* p1 = data->xpos + 3 * b1;
    const mjtNum* q1 = data->xquat + 4 * b1;
    const mjtNum* p2 = data->xpos + 3 * b2;
    const mjtNum* q2 = data->xquat + 4 * b2;

    mjtNum dp[3] = {p2[0] - p1[0], p2[1] - p1[1], p2[2] - p1[2]};
    mjtNum q1_inv[4];
    quatConjugate(q1, q1_inv);
    mjtNum rel_p[3];
    quatRotateVec(q1_inv, dp, rel_p);
    mjtNum rel_q[4];
    quatMultiply(q1_inv, q2, rel_q);
    if (rel_q[0] < 0.0)
    {
      for (int i = 0; i < 4; ++i) rel_q[i] = -rel_q[i];
    }

    mjtNum* eq_data = model_->eq_data + mjNEQDATA * eq_id_;
    // Weld data layout (verified experimentally): anchor(3) at body1 origin,
    // relpose translation(3) = body2 origin in body1 frame, relpose quaternion wxyz(4).
    eq_data[0] = 0.0;
    eq_data[1] = 0.0;
    eq_data[2] = 0.0;
    eq_data[3] = rel_p[0];
    eq_data[4] = rel_p[1];
    eq_data[5] = rel_p[2];
    eq_data[6] = rel_q[0];
    eq_data[7] = rel_q[1];
    eq_data[8] = rel_q[2];
    eq_data[9] = rel_q[3];

    data->eq_active[eq_id_] = 1;
    RCLCPP_INFO(logger_, "weld ATTACHED (b1=%d b2=%d, rel_p=[%.3f %.3f %.3f])",
                b1, b2, rel_p[0], rel_p[1], rel_p[2]);
  }
  else if (!cached_cmd_ && active)
  {
    data->eq_active[eq_id_] = 0;
    RCLCPP_INFO(logger_, "weld RELEASED");
  }
}

void SuctionPlugin::on_reset(mjData* data)
{
  // MuJoCo 框架已把 eq_active 恢复为 MJCF 的 eq_active0(=false)；
  // 这里只清掉任务层残留的命令，避免复位后立刻重新吸附。
  {
    std::lock_guard<std::mutex> lock(cmd_mutex_);
    latest_cmd_ = false;
    cached_cmd_ = false;
  }
  if (eq_id_ >= 0)
  {
    data->eq_active[eq_id_] = 0;
  }
}

void SuctionPlugin::cleanup()
{
  tool_sub_.reset();
  node_.reset();
}

}  // namespace mujoco_ros2_control_plugins

PLUGINLIB_EXPORT_CLASS(mujoco_ros2_control_plugins::SuctionPlugin,
                       mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase)
