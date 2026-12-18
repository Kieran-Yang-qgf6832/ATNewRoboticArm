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

/**
 * @file task_blackboard_keys.hpp
 * @brief 跨步骤共享数据的键名约定
 */

#pragma once

namespace task_blackboard_keys {

inline constexpr char kHandoverCategory[] = "handover.category";
inline constexpr char kHandoverTargetFrame[] = "handover.target_frame";
inline constexpr char kHandoverBigDone[] = "handover.big_done";
inline constexpr char kHandoverSkyDone[] = "handover.sky_done";
inline constexpr char kHandoverQuit[] = "handover.quit";

inline constexpr char kStackFull[] = "stack.full";

inline constexpr char kFrameAuto[] = "auto";

} // namespace task_blackboard_keys