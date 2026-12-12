#include "step_types.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "step_registry.hpp"

namespace {

/**
 * @brief 步骤词汇表条目
 *
 * 词汇表是**封闭集合**：因为本项目不新增控制算法，步骤类型基本不会增长；
 * 新增任务 = 组合已有类型 + 改目标点，不需要写 C++。
 */
struct Entry {
    const char* type;
    bool requires_idel;
    bool needs_duration;
    const char* exp_state; ///< 控制器状态名；nullptr 表示本步骤不切换控制器状态
};

/// 全部步骤类型。requires_idel 对应控制器侧「只能从 idel 进入、只能切回 idel」的约束。
const Entry kStepTable[] = {
    {"wait", false, true, nullptr},            // 不切换控制器状态，纯等待
    {"idel", false, false, "idel"},            // 切回 idel 并锁定当前位置
    {"reset", true, false, "reset"},           // 复位；ResetState::enter 要求 last_state == idel
    {"joint_move", false, true, "joint_traj"}, // 关节空间轨迹
    {"joint_waypoints", false, false, "joint_traj"}, // 关节空间多路点轨迹；时长由控制器自动规划
    {"joint_console", true, false, "joint_traj"}, // 终端/Qt UI 交互式关节运动；用户接管，要求 idel 进出
    {"cart_move", false, true, "cart_traj"},   // 笛卡尔空间轨迹（严格保持姿态）
    {"cart_waypoints", false, false, "cart_traj"}, // 笛卡尔空间多路点轨迹；时长由控制器自动规划
    {"pos_move", false, true, "cart_traj"},    // 位置绝对目标；可选 orientation 约束 link6 z 轴
    {"box_move", false, true, "cart_traj"},    // 读取视觉目标面 TF，移动到箱体位姿（5D，不可达回退位置）
    {"admittance_move", false, true, "admittance"}, // 导纳控制下的期望轨迹
    {"tool", false, false, nullptr},           // 末端执行器开关量
    {"teach", true, true, "teach_pendant"},    // 示教；TeachPendantState 要求 idel 进出
    {"measure", true, true, "measure"},        // 参数辨识；ParamterMeasureState 要求 idel 进出
};

constexpr std::size_t kStepTableSize = sizeof(kStepTable) / sizeof(kStepTable[0]);

const Entry* find_entry(const std::string& type) {
    for (std::size_t i = 0; i < kStepTableSize; ++i) {
        if (type == kStepTable[i].type) {
            return &kStepTable[i];
        }
    }
    return nullptr;
}

/// 字段白名单：出现白名单外的键直接拒绝，避免拼错字段被静默忽略。
bool is_allowed_field(const std::string& key) {
    static const char* kAllowed[] = {
        "type", "duration", "tolerance", "to", "target", "waypoints", "offset", "position", "orientation",
        "frame", "tool_offset", "max_drift_deg", "action", "ui", "pregrasp_distance",
        "pregrasp_search_radius", "pregrasp_search_step"};
    for (const char* allowed : kAllowed) {
        if (key == allowed) {
            return true;
        }
    }
    return false;
}

} // namespace

StepSpec step_spec(const std::string& type) {
    StepSpec spec;
    const Entry* entry = find_entry(type);
    if (entry != nullptr) {
        spec.known          = true;
        spec.requires_idel  = entry->requires_idel;
        spec.needs_duration = entry->needs_duration;
        spec.exp_state      = entry->exp_state;
    }
    return spec;
}

std::vector<std::string> known_step_types() {
    std::vector<std::string> names;
    names.reserve(kStepTableSize);
    for (std::size_t i = 0; i < kStepTableSize; ++i) {
        names.emplace_back(kStepTable[i].type);
    }
    return names;
}

static bool parse_step_impl(const YAML::Node& node, const std::function<StepDescriptor(const std::string&)>& lookup,
                            const std::vector<std::string>& known_names, bool enforce_duration, Step* step,
                            std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (step == nullptr) {
        return fail("internal error: null step");
    }
    if (!node.IsMap()) {
        return fail("each step must be a mapping, e.g. {type: idel}");
    }

    try {
        *step           = Step{};
        step->yaml_line = node.Mark().line + 1; // yaml-cpp 行号从 0 起，转成 1 起便于对日志

        if (!node["type"] || !node["type"].IsScalar()) {
            return fail("step is missing the required scalar field 'type'");
        }
        step->type = node["type"].as<std::string>();

        for (const auto& field : node) {
            if (!field.first.IsScalar()) {
                return fail("step fields must be scalar keys");
            }
            const std::string key = field.first.as<std::string>();
            if (!is_allowed_field(key)) {
                return fail("unknown field '" + key + "' in step of type '" + step->type + "'");
            }
            if (key.rfind("pregrasp_", 0) == 0 && step->type != "box_pregrasp") {
                return fail("field '" + key + "' is only valid for box_pregrasp");
            }
        }

        const StepDescriptor spec = lookup(step->type);
        if (!spec.known) {
            std::string known;
            for (const auto& name : known_names) {
                known += (known.empty() ? "" : ", ") + name;
            }
            return fail("unknown step type '" + step->type + "'; known types: " + known);
        }

        if (node["duration"]) {
            if (!node["duration"].IsScalar()) {
                return fail("'duration' must be a number");
            }
            step->duration = node["duration"].as<double>();
        }
        if (enforce_duration && spec.needs_duration && !(step->duration > 0.0)) {
            return fail("step type '" + step->type + "' requires a positive 'duration'");
        }

        if (node["tolerance"]) {
            if (!node["tolerance"].IsScalar()) {
                return fail("'tolerance' must be a number");
            }
            step->tolerance = node["tolerance"].as<double>();
            if (step->tolerance < 0.0) {
                return fail("'tolerance' must be non-negative");
            }
        }

        if (node["to"]) {
            if (!node["to"].IsScalar()) {
                return fail("'to' must be a point name");
            }
            step->to = node["to"].as<std::string>();
        }
        if (node["target"]) {
            if (!node["target"].IsSequence()) {
                return fail("'target' must be a list of joint angles");
            }
            step->target = node["target"].as<std::vector<double>>();
        }
        if (node["offset"]) {
            if (!node["offset"].IsSequence()) {
                return fail("'offset' must be a list");
            }
            step->offset = node["offset"].as<std::vector<double>>();
        }
        if (node["waypoints"]) {
            const YAML::Node& waypoints = node["waypoints"];
            if (!waypoints.IsSequence()) {
                return fail("'waypoints' must be a list of waypoints (each waypoint is a list of numbers)");
            }
            std::vector<std::vector<double>> parsed;
            parsed.reserve(waypoints.size());
            for (std::size_t i = 0; i < waypoints.size(); ++i) {
                const YAML::Node& point = waypoints[i];
                if (!point.IsSequence()) {
                    return fail("'waypoints[" + std::to_string(i) + "]' must be a list of numbers");
                }
                std::vector<double> values;
                values.reserve(point.size());
                for (std::size_t j = 0; j < point.size(); ++j) {
                    if (!point[j].IsScalar()) {
                        return fail("'waypoints[" + std::to_string(i) + "][" + std::to_string(j) + "]' must be a number");
                    }
                    values.push_back(point[j].as<double>());
                }
                parsed.push_back(std::move(values));
            }
            step->waypoints = std::move(parsed);
        }
        if (node["action"]) {
            if (!node["action"].IsScalar()) {
                return fail("'action' must be a string");
            }
            step->action = node["action"].as<std::string>();
        }
        if (node["position"]) {
            if (!node["position"].IsSequence()) {
                return fail("'position' must be a list of 3 coordinates");
            }
            step->position = node["position"].as<std::vector<double>>();
        }
        if (node["orientation"]) {
            if (!node["orientation"].IsSequence()) {
                return fail("'orientation' must be a quaternion [x, y, z, w]");
            }
            step->orientation = node["orientation"].as<std::vector<double>>();
        }
        if (node["frame"]) {
            if (!node["frame"].IsScalar()) {
                return fail("'frame' must be a TF frame name");
            }
            step->frame = node["frame"].as<std::string>();
        }
        if (node["tool_offset"]) {
            if (!node["tool_offset"].IsScalar()) {
                return fail("'tool_offset' must be a number");
            }
            step->tool_offset     = node["tool_offset"].as<double>();
            step->has_tool_offset = true;
        }
        if (node["ui"]) {
            if (!node["ui"].IsScalar()) {
                return fail("'ui' must be a boolean");
            }
            step->ui = node["ui"].as<bool>();
        }
        if (node["max_drift_deg"]) {
            if (!node["max_drift_deg"].IsScalar()) {
                return fail("'max_drift_deg' must be a number");
            }
            step->max_drift_deg = node["max_drift_deg"].as<double>();
            if (step->max_drift_deg < 0.0) {
                return fail("'max_drift_deg' must be non-negative");
            }
        }
        if (node["pregrasp_distance"]) {
            if (!node["pregrasp_distance"].IsScalar()) {
                return fail("'pregrasp_distance' must be a number");
            }
            step->pregrasp_distance = node["pregrasp_distance"].as<double>();
            if (step->pregrasp_distance < 0.0) {
                return fail("'pregrasp_distance' must be non-negative");
            }
        }
        if (node["pregrasp_search_radius"]) {
            if (!node["pregrasp_search_radius"].IsScalar()) {
                return fail("'pregrasp_search_radius' must be a number");
            }
            step->pregrasp_search_radius = node["pregrasp_search_radius"].as<double>();
            if (step->pregrasp_search_radius < 0.0) {
                return fail("'pregrasp_search_radius' must be non-negative");
            }
        }
        if (node["pregrasp_search_step"]) {
            if (!node["pregrasp_search_step"].IsScalar()) {
                return fail("'pregrasp_search_step' must be a number");
            }
            step->pregrasp_search_step = node["pregrasp_search_step"].as<double>();
            if (step->pregrasp_search_step < 0.0) {
                return fail("'pregrasp_search_step' must be non-negative");
            }
        }
    } catch (const std::exception& exception) {
        return fail(std::string("malformed step: ") + exception.what());
    }

    return true;
}
bool parse_step(const YAML::Node& node, const StepRegistry& registry, Step* step, std::string* error) {
    return parse_step_impl(
        node, [&registry](const std::string& type) { return registry.descriptor(type); }, registry.known_types(), true,
        step, error);
}

bool parse_step_defaults(const YAML::Node& node, const StepRegistry& registry, Step* step, std::string* error) {
    return parse_step_impl(
        node, [&registry](const std::string& type) { return registry.descriptor(type); }, registry.known_types(),
        false, step, error);
}

bool parse_step(const YAML::Node& node, Step* step, std::string* error) {
    return parse_step_impl(
        node,
        [](const std::string& type) {
            const StepSpec spec = step_spec(type);
            return StepDescriptor{spec.known, type, spec.requires_idel, spec.needs_duration, spec.exp_state};
        },
        known_step_types(), true, step, error);
}
