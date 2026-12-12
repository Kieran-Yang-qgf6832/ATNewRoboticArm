/**
 * @file step_defaults.hpp
 * @brief 步骤级默认值（与 executor/steps/<step>/<step>.yaml 保持一致）
 *
 * YAML 默认文件是配置层的默认值；这里提供代码兜底，保证安装目录缺失时
 * 行为与重构前完全一致。
 */

#pragma once

#include <cstddef>

namespace step_defaults {

constexpr double kJointTolerance = 0.01;
constexpr double kCartTolerance  = 0.005;
constexpr double kBoxTolerance   = 10.0;
constexpr std::size_t kMaxWaypoints = 8;

} // namespace step_defaults