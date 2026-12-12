#include "config/task_config_loader.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "motion_common.hpp"

namespace {

bool fail_message(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

bool parse_tool_section(const YAML::Node& root, ToolConfig* tool, std::string* error) {
    if (!root["tool"]) {
        return true;
    }
    const YAML::Node& node = root["tool"];
    if (!node.IsMap()) {
        return fail_message(error, "'tool' must be a mapping");
    }
    if (node["name"]) {
        tool->name = node["name"].as<std::string>();
    }
    if (node["on"]) {
        tool->on = node["on"].as<std::string>();
    }
    if (node["off"]) {
        tool->off = node["off"].as<std::string>();
    }
    return true;
}

bool parse_points_section(const YAML::Node& root, std::map<std::string, std::vector<double>>* points,
                          std::string* error) {
    if (!root["points"]) {
        return true;
    }
    const YAML::Node& node = root["points"];
    if (!node.IsMap()) {
        return fail_message(error, "'points' must be a mapping of name -> joint values");
    }
    for (const auto& entry : node) {
        const std::string name = entry.first.as<std::string>();
        if (!entry.second.IsSequence()) {
            return fail_message(error, "point '" + name + "' must be a list of joint values");
        }
        (*points)[name] = entry.second.as<std::vector<double>>();
    }
    return true;
}

bool parse_positions_section(const YAML::Node& root, std::map<std::string, std::vector<double>>* positions,
                             std::string* error) {
    if (!root["positions"]) {
        return true;
    }
    const YAML::Node& node = root["positions"];
    if (!node.IsMap()) {
        return fail_message(error, "'positions' must be a mapping of name -> [x, y, z]");
    }
    for (const auto& entry : node) {
        const std::string name = entry.first.as<std::string>();
        if (!entry.second.IsSequence()) {
            return fail_message(error, "position '" + name + "' must be a list of 3 coordinates");
        }
        const auto values = entry.second.as<std::vector<double>>();
        if (values.size() != 3) {
            return fail_message(error, "position '" + name + "' needs 3 coordinates, got "
                                       + std::to_string(values.size()));
        }
        for (const double value : values) {
            if (!std::isfinite(value)) {
                return fail_message(error, "position '" + name + "' contains a non-finite value");
            }
        }
        (*positions)[name] = values;
    }
    return true;
}

bool parse_position_move_section(const YAML::Node& root, double* max_drift_deg, double* axis_tolerance_deg,
                                 std::string* error) {
    if (!root["position_move"]) {
        return true;
    }
    const YAML::Node& node = root["position_move"];
    if (!node.IsMap()) {
        return fail_message(error, "'position_move' must be a mapping");
    }
    if (node["max_drift_deg"]) {
        if (!node["max_drift_deg"].IsScalar()) {
            return fail_message(error, "'position_move.max_drift_deg' must be a number");
        }
        const double value = node["max_drift_deg"].as<double>();
        if (value < 0.0) {
            return fail_message(error, "'position_move.max_drift_deg' must be non-negative");
        }
        *max_drift_deg = value;
    }
    if (node["axis_tolerance_deg"]) {
        if (!node["axis_tolerance_deg"].IsScalar()) {
            return fail_message(error, "'position_move.axis_tolerance_deg' must be a number");
        }
        const double value = node["axis_tolerance_deg"].as<double>();
        if (!(value > 0.0)) {
            return fail_message(error, "'position_move.axis_tolerance_deg' must be positive");
        }
        *axis_tolerance_deg = value;
    }
    return true;
}

bool parse_box_move_section(const YAML::Node& root, BoxMoveConfig* box, std::string* error) {
    if (!root["box_move"]) {
        return true;
    }
    const YAML::Node& node = root["box_move"];
    if (!node.IsMap()) {
        return fail_message(error, "'box_move' must be a mapping");
    }
    if (node["frame"]) {
        if (!node["frame"].IsScalar()) {
            return fail_message(error, "'box_move.frame' must be a frame name");
        }
        box->frame = node["frame"].as<std::string>();
        if (box->frame.empty()) {
            return fail_message(error, "'box_move.frame' must not be empty");
        }
    }
    if (node["tool_offset"]) {
        if (!node["tool_offset"].IsScalar()) {
            return fail_message(error, "'box_move.tool_offset' must be a number");
        }
        const double value = node["tool_offset"].as<double>();
        if (!std::isfinite(value) || value < 0.0) {
            return fail_message(error, "'box_move.tool_offset' must be a finite non-negative number");
        }
        box->tool_offset = value;
    }
    if (node["target_timeout"]) {
        if (!node["target_timeout"].IsScalar()) {
            return fail_message(error, "'box_move.target_timeout' must be a number");
        }
        const double value = node["target_timeout"].as<double>();
        if (!(value > 0.0)) {
            return fail_message(error, "'box_move.target_timeout' must be positive");
        }
        box->target_timeout = value;
    }
    if (node["max_age"]) {
        if (!node["max_age"].IsScalar()) {
            return fail_message(error, "'box_move.max_age' must be a number");
        }
        const double value = node["max_age"].as<double>();
        if (!(value > 0.0)) {
            return fail_message(error, "'box_move.max_age' must be positive");
        }
        box->max_age = value;
    }
    return true;
}

bool parse_pregrasp_section(const YAML::Node& root, PregraspConfig* pregrasp, std::string* error) {
    if (!root["pregrasp"]) {
        return true;
    }
    const YAML::Node& node = root["pregrasp"];
    if (!node.IsMap()) {
        return fail_message(error, "'pregrasp' must be a mapping");
    }

    const auto read_double = [&](const char* key, double* target, bool allow_zero) {
        if (!node[key]) {
            return true;
        }
        if (!node[key].IsScalar()) {
            return fail_message(error, std::string("'pregrasp.") + key + "' must be a number");
        }
        const double value = node[key].as<double>();
        if (!std::isfinite(value) || (allow_zero ? value < 0.0 : !(value > 0.0))) {
            return fail_message(
                error, std::string("'pregrasp.") + key + "' must be a finite "
                           + (allow_zero ? "non-negative" : "positive") + " number");
        }
        *target = value;
        return true;
    };

    if (!read_double("distance", &pregrasp->distance, false)) {
        return false;
    }
    if (!read_double("search_radius", &pregrasp->search_radius, true)) {
        return false;
    }
    if (!read_double("search_step", &pregrasp->search_step, false)) {
        return false;
    }
    if (!read_double("snapshot_drift_tolerance", &pregrasp->snapshot_drift_tolerance, true)) {
        return false;
    }
    if (!read_double("service_wait_s", &pregrasp->service_wait_s, false)) {
        return false;
    }
    if (!read_double("request_timeout_s", &pregrasp->request_timeout_s, false)) {
        return false;
    }
    if (!read_double("search_budget_s", &pregrasp->search_budget_s, false)) {
        return false;
    }

    if (node["direction_count"]) {
        if (!node["direction_count"].IsScalar()) {
            return fail_message(error, "'pregrasp.direction_count' must be an integer");
        }
        const int value = node["direction_count"].as<int>();
        if (value < 0 || value > 64) {
            return fail_message(error, "'pregrasp.direction_count' must be within 0..64");
        }
        pregrasp->direction_count = value;
    }

    for (const auto& entry : node) {
        const std::string key = entry.first.as<std::string>();
        if (key != "distance" && key != "search_radius" && key != "search_step"
            && key != "snapshot_drift_tolerance" && key != "service_wait_s" && key != "request_timeout_s"
            && key != "search_budget_s" && key != "direction_count") {
            return fail_message(error, "unknown field 'pregrasp." + key + "'");
        }
    }
    return true;
}

bool parse_joint_limits_section(const YAML::Node& root, const std::vector<std::string>& joints,
                                JointLimitConfig* limits, std::string* error) {
    const std::size_t joint_count = joints.size();
    limits->max_step_rad          = 0.0;
    limits->min.assign(joint_count, -std::numeric_limits<double>::infinity());
    limits->max.assign(joint_count, std::numeric_limits<double>::infinity());

    if (!root["joint_limits"]) {
        return true;
    }
    const YAML::Node& node = root["joint_limits"];
    if (!node.IsMap()) {
        return fail_message(error, "'joint_limits' must be a mapping");
    }
    for (const auto& entry : node) {
        const std::string key = entry.first.as<std::string>();
        if (key == "max_step_rad") {
            if (!entry.second.IsScalar()) {
                return fail_message(error, "'joint_limits.max_step_rad' must be a number");
            }
            const double max_step_rad = entry.second.as<double>();
            if (max_step_rad < 0.0) {
                return fail_message(error, "'joint_limits.max_step_rad' must be non-negative");
            }
            limits->max_step_rad = max_step_rad;
            continue;
        }
        if (key != "joints") {
            return fail_message(error, "unknown field '" + key
                                           + "' in 'joint_limits' (expected 'max_step_rad' or 'joints')");
        }
        if (!entry.second.IsMap()) {
            return fail_message(error, "'joint_limits.joints' must be a mapping of joint name -> {min, max}");
        }
        for (const auto& joint_entry : entry.second) {
            const std::string joint_name = joint_entry.first.as<std::string>();
            const auto it                = std::find(joints.begin(), joints.end(), joint_name);
            if (it == joints.end()) {
                return fail_message(error, "'joint_limits' refers to unknown joint '" + joint_name
                                               + "'; known joints: " + join_strings(joints));
            }
            const auto index        = static_cast<std::size_t>(std::distance(joints.begin(), it));
            const YAML::Node& range = joint_entry.second;
            if (!range.IsMap() || !range["min"] || !range["max"]) {
                return fail_message(error, "joint limit '" + joint_name
                                               + "' must be a mapping with 'min' and 'max'");
            }
            const double min_rad = range["min"].as<double>();
            const double max_rad = range["max"].as<double>();
            if (!(min_rad < max_rad)) {
                return fail_message(error, "joint limit '" + joint_name + "' requires min < max");
            }
            limits->min[index] = min_rad;
            limits->max[index] = max_rad;
        }
    }
    return true;
}

void merge_step_defaults(Step* step, const Step& defaults) {
    if (step->duration == 0.0) {
        step->duration = defaults.duration;
    }
    if (step->tolerance == 0.0) {
        step->tolerance = defaults.tolerance;
    }
    if (step->target.empty()) {
        step->target = defaults.target;
    }
    if (step->waypoints.empty()) {
        step->waypoints = defaults.waypoints;
    }
    if (step->offset.empty()) {
        step->offset = defaults.offset;
    }
    if (step->position.empty()) {
        step->position = defaults.position;
    }
    if (step->orientation.empty()) {
        step->orientation = defaults.orientation;
    }
    if (step->action.empty()) {
        step->action = defaults.action;
    }
    if (step->to.empty()) {
        step->to = defaults.to;
    }
    if (step->frame.empty()) {
        step->frame = defaults.frame;
    }
    if (!step->has_tool_offset && defaults.has_tool_offset) {
        step->tool_offset     = defaults.tool_offset;
        step->has_tool_offset = true;
    }
    if (!step->ui) {
        step->ui = defaults.ui;
    }
    if (step->max_drift_deg == 0.0) {
        step->max_drift_deg = defaults.max_drift_deg;
    }
}

std::string locate(const std::string& sequence, std::size_t index, const Step& step) {
    return "sequence '" + sequence + "' step #" + std::to_string(index + 1) + " (line "
           + std::to_string(step.yaml_line) + ", type '" + step.type + "')";
}

} // namespace

TaskConfigLoader::TaskConfigLoader(TaskConfigLoaderOptions options)
    : options_(std::move(options)) {}

bool TaskConfigLoader::read_file(const std::string& path, YAML::Node* root, std::string* error) const {
    if (root == nullptr) {
        return fail_message(error, "internal error: null YAML root");
    }
    try {
        *root = YAML::LoadFile(path);
    } catch (const std::exception& exception) {
        return fail_message(error, "cannot load task config '" + path + "': " + exception.what());
    }
    return true;
}

bool TaskConfigLoader::load_globals(const YAML::Node& root, TaskConfig* config, std::string* error) const {
    if (config == nullptr) {
        return fail_message(error, "internal error: null TaskConfig");
    }
    *config             = TaskConfig{};
    config->joint_count = options_.joints.size();
    try {
        if (!parse_tool_section(root, &config->tool, error)) {
            return false;
        }
        if (!parse_points_section(root, &config->points, error)) {
            return false;
        }
        if (!parse_positions_section(root, &config->positions, error)) {
            return false;
        }
        if (!parse_position_move_section(root, &config->max_drift_deg, &config->axis_tolerance_deg, error)) {
            return false;
        }
        if (!parse_box_move_section(root, &config->box_move, error)) {
            return false;
        }
        if (!parse_pregrasp_section(root, &config->pregrasp, error)) {
            return false;
        }
        if (!parse_joint_limits_section(root, options_.joints, &config->joint_limits, error)) {
            return false;
        }
    } catch (const std::exception& exception) {
        return fail_message(error, std::string("malformed task config: ") + exception.what());
    }
    return true;
}

bool TaskConfigLoader::load_sequences(const YAML::Node& root, const StepRegistry& registry, TaskConfig* config,
                                      std::string* error) const {
    if (config == nullptr) {
        return fail_message(error, "internal error: null TaskConfig");
    }
    try {
        if (!root["sequences"] || !root["sequences"].IsMap()) {
            return fail_message(error, "task config must contain a 'sequences' mapping");
        }

        std::map<std::string, Step> defaults_cache;
        std::map<std::string, bool> defaults_found;

        for (const auto& entry : root["sequences"]) {
            const std::string sequence_name = entry.first.as<std::string>();
            const YAML::Node& sequence      = entry.second;
            if (!sequence.IsMap() || !sequence["steps"]) {
                return fail_message(error,
                                    "sequence '" + sequence_name + "' must be a mapping containing 'steps'");
            }
            const YAML::Node& steps = sequence["steps"];
            if (!steps.IsSequence() || steps.size() == 0) {
                return fail_message(error, "sequence '" + sequence_name + "' must have a non-empty 'steps' list");
            }

            std::vector<Step> parsed;
            parsed.reserve(steps.size());
            for (std::size_t i = 0; i < steps.size(); ++i) {
                Step step;
                std::string step_error;
                if (!parse_step(steps[i], registry, &step, &step_error)) {
                    return fail_message(
                        error, "sequence '" + sequence_name + "' step #" + std::to_string(i + 1) + ": " + step_error);
                }

                if (defaults_found.find(step.type) == defaults_found.end()) {
                    Step defaults;
                    bool found = false;
                    std::string defaults_error;
                    if (!load_step_defaults(step.type, registry, &defaults, &found, &defaults_error)) {
                        return fail_message(error, defaults_error);
                    }
                    defaults_cache[step.type] = std::move(defaults);
                    defaults_found[step.type] = found;
                }
                if (defaults_found[step.type]) {
                    merge_step_defaults(&step, defaults_cache[step.type]);
                }

                const StepHandler* handler = registry.find(step.type);
                if (handler == nullptr) {
                    return fail_message(error, locate(sequence_name, i, step) + ": no handler registered");
                }
                if (!handler->validate(&step, &step_error)) {
                    return fail_message(error, locate(sequence_name, i, step) + ": " + step_error);
                }
                parsed.push_back(std::move(step));
            }
            config->sequences[sequence_name] = std::move(parsed);
        }
    } catch (const std::exception& exception) {
        return fail_message(error, std::string("malformed task config: ") + exception.what());
    }
    return true;
}

bool TaskConfigLoader::load_step_defaults(const std::string& type, const StepRegistry& registry, Step* defaults,
                                          bool* found, std::string* error) const {
    if (found == nullptr || defaults == nullptr) {
        return fail_message(error, "internal error: null step defaults output");
    }
    *found = false;
    if (options_.steps_dir.empty()) {
        return true;
    }
    const std::string path = options_.steps_dir + "/" + type + "/" + type + ".yaml";
    std::ifstream stream(path);
    if (!stream.good()) {
        return true;
    }

    try {
        const YAML::Node node = YAML::LoadFile(path);
        std::string parse_error;
        if (!parse_step_defaults(node, registry, defaults, &parse_error)) {
            return fail_message(error, "step defaults '" + path + "': " + parse_error);
        }
    } catch (const std::exception& exception) {
        return fail_message(error, "cannot load step defaults '" + path + "': " + exception.what());
    }
    *found = true;
    return true;
}