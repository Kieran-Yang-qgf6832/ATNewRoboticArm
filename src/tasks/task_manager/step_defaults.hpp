/**
 * @file step_defaults.hpp
 * @brief 步骤级默认值（与 steps/<step>/<step>.yaml 保持一致）
 *
 * YAML 默认文件是配置层的默认值；这里提供代码兜底，保证安装目录缺失时
 * 行为与重构前完全一致。
 */

#pragma once

#include <cstddef>

namespace step_defaults {

constexpr double kJointTolerance = 0.01;
/// box_pregrasp 的关节到位容差：交接区 pregrasp 的已知静态残差约 0.019 rad
constexpr double kPregraspTolerance = 0.02;
constexpr double kCartTolerance  = 0.005;
/// box_move 安全默认容差：5 cm；硬上限见 BoxMoveHandler::descriptor().max_tolerance
constexpr double kBoxTolerance   = 0.05;
constexpr std::size_t kMaxWaypoints = 8;

} // namespace step_defaults