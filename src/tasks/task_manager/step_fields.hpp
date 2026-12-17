/**
 * @file step_fields.hpp
 * @brief 步骤字段使用情况（语法层字段是否被显式给出）
 */

#pragma once

#include "task_manager/step_types.hpp"

struct StepFieldUsage {
    bool target{false};
    bool waypoints{false};
    bool to{false};
    bool offset{false};
    bool action{false};
    bool mode{false};
    bool timeout{false};
    bool orientation{false};
    bool frame{false};
    bool use_cached_snapshot{false};
    bool tool_offset{false};
    bool ui{false};
    bool position{false};
    bool max_drift{false};
    bool places{false};
    bool payloads{false};

    explicit StepFieldUsage(const Step& step)
        : target(!step.target.empty())
        , waypoints(!step.waypoints.empty())
        , to(!step.to.empty())
        , offset(!step.offset.empty())
        , action(!step.action.empty())
        , mode(!step.mode.empty())
        , timeout(step.has_timeout)
        , orientation(!step.orientation.empty())
        , frame(!step.frame.empty())
        , use_cached_snapshot(step.use_cached_snapshot)
        , tool_offset(step.has_tool_offset)
        , ui(step.ui)
        , position(!step.position.empty())
        , max_drift(step.max_drift_deg > 0.0)
        , places(!step.places.empty())
        , payloads(!step.payload_refs.empty()) {}

    /// @return 是否使用了任何可选字段
    bool any() const {
        return target || waypoints || to || offset || action || mode || timeout || orientation || frame
               || use_cached_snapshot || tool_offset || ui || position || max_drift || places || payloads;
    }
};