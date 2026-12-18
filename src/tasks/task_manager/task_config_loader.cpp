#include "task_manager/task_config_loader.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <exception>
#include <filesystem>
#include <fstream>
#include <limits>
#include <map>
#include <string>
#include <utility>
#include <vector>

#include "modules/motion_common.hpp"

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
                                 const TaskConfigLoaderOptions& options, std::string* error) {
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
        if (value > options.max_drift_deg) {
            return fail_message(
                error, "'position_move.max_drift_deg' exceeds the safety limit "
                           + std::to_string(options.max_drift_deg) + " deg (got " + std::to_string(value) + ")");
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
        if (value > options.max_axis_tolerance_deg) {
            return fail_message(
                error, "'position_move.axis_tolerance_deg' exceeds the safety limit "
                           + std::to_string(options.max_axis_tolerance_deg) + " deg (got " + std::to_string(value)
                           + ")");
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

bool parse_stack_section(const YAML::Node& root, StackConfig* stack, std::string* error) {
    if (!root["stack"]) {
        return true;
    }
    const YAML::Node& node = root["stack"];
    if (!node.IsMap()) {
        return fail_message(error, "'stack' must be a mapping");
    }
    if (!node["layers"] || !node["layers"].IsMap()) {
        return fail_message(error, "'stack.layers' must be a mapping of layer -> placement params");
    }
    for (const auto& entry : node["layers"]) {
        if (!entry.first.IsScalar()) {
            return fail_message(error, "'stack.layers' keys must be integers");
        }
        int layer = -1;
        try {
            layer = entry.first.as<int>();
        } catch (const std::exception&) {
            return fail_message(error, "'stack.layers' keys must be integers");
        }
        if (layer < 0) {
            return fail_message(error, "'stack.layers' keys must be non-negative");
        }
        const YAML::Node& layer_node = entry.second;
        if (!layer_node.IsMap()) {
            return fail_message(error, "'stack.layers." + std::to_string(layer) + "' must be a mapping");
        }
        for (const auto& field : layer_node) {
            const std::string key = field.first.as<std::string>();
            if (key != "offset" && key != "orientation" && key != "descend" && key != "descend_duration"
                && key != "retreat" && key != "retreat_duration") {
                return fail_message(
                    error, "unknown field 'stack.layers." + std::to_string(layer) + "." + key + "'");
            }
        }
        StackLayerConfig parsed;
        if (!layer_node["offset"] || !layer_node["offset"].IsSequence()) {
            return fail_message(
                error, "'stack.layers." + std::to_string(layer) + ".offset' must be a 3-element list");
        }
        parsed.offset = layer_node["offset"].as<std::vector<double>>();
        if (parsed.offset.size() != 3) {
            return fail_message(
                error, "'stack.layers." + std::to_string(layer) + ".offset' must have 3 elements");
        }
        for (const double value : parsed.offset) {
            if (!std::isfinite(value)) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".offset' contains a non-finite value");
            }
        }
        if (layer_node["orientation"]) {
            if (!layer_node["orientation"].IsSequence()) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".orientation' must be a 4-element list");
            }
            parsed.orientation = layer_node["orientation"].as<std::vector<double>>();
            if (parsed.orientation.size() != 4) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".orientation' must have 4 elements");
            }
            for (const double value : parsed.orientation) {
                if (!std::isfinite(value)) {
                    return fail_message(
                        error, "'stack.layers." + std::to_string(layer)
                                   + ".orientation' contains a non-finite value");
                }
            }
        }
        if (layer_node["descend"]) {
            if (!layer_node["descend"].IsScalar()) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".descend' must be a number");
            }
            parsed.descend = layer_node["descend"].as<double>();
            if (!std::isfinite(parsed.descend) || parsed.descend < 0.0) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".descend' must be non-negative");
            }
        }
        if (layer_node["descend_duration"]) {
            if (!layer_node["descend_duration"].IsScalar()) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".descend_duration' must be a number");
            }
            parsed.descend_duration = layer_node["descend_duration"].as<double>();
            if (!std::isfinite(parsed.descend_duration) || !(parsed.descend_duration > 0.0)) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".descend_duration' must be positive");
            }
        }
        if (layer_node["retreat"]) {
            if (!layer_node["retreat"].IsSequence()) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".retreat' must be a 3-element list");
            }
            parsed.retreat = layer_node["retreat"].as<std::vector<double>>();
            if (parsed.retreat.size() != 3) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".retreat' must have 3 elements");
            }
            for (const double value : parsed.retreat) {
                if (!std::isfinite(value)) {
                    return fail_message(
                        error, "'stack.layers." + std::to_string(layer) + ".retreat' contains a non-finite value");
                }
            }
        }
        if (layer_node["retreat_duration"]) {
            if (!layer_node["retreat_duration"].IsScalar()) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".retreat_duration' must be a number");
            }
            parsed.retreat_duration = layer_node["retreat_duration"].as<double>();
            if (!std::isfinite(parsed.retreat_duration) || !(parsed.retreat_duration > 0.0)) {
                return fail_message(
                    error, "'stack.layers." + std::to_string(layer) + ".retreat_duration' must be positive");
            }
        }
        stack->layers[layer] = parsed;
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

bool parse_payload_library(const YAML::Node& root, std::map<std::string, PayloadSpec>* payloads,
                           std::string* error) {
    if (!root["payloads"]) {
        return true;
    }
    const YAML::Node& node = root["payloads"];
    if (!node.IsMap()) {
        return fail_message(error, "'payloads' must be a mapping of name -> payload");
    }
    for (const auto& entry : node) {
        if (!entry.first.IsScalar() || !entry.second.IsMap()) {
            return fail_message(error, "'payloads' entries must be name -> mapping");
        }
        const std::string name = entry.first.as<std::string>();
        if (name.empty()) {
            return fail_message(error, "'payloads' entry names must not be empty");
        }
        PayloadSpec spec;
        if (!parse_payload_yaml(entry.second, "'payloads." + name + "'", &spec, error)) {
            return false;
        }
        spec.name = name;
        if (!payloads->emplace(name, std::move(spec)).second) {
            return fail_message(error, "duplicate payload name '" + name + "'");
        }
    }
    return true;
}

bool resolve_step_payload(Step* step, const std::map<std::string, PayloadSpec>& payload_library,
                          std::string* error) {
    if (step == nullptr) {
        return fail_message(error, "internal error: null step");
    }
    if (!step->payload_ref.empty()) {
        const auto it = payload_library.find(step->payload_ref);
        if (it == payload_library.end()) {
            return fail_message(error, "references unknown payload '" + step->payload_ref + "'");
        }
        step->payload     = it->second;
        step->has_payload = true;
        step->payload_ref.clear();
    }
    for (const auto& entry : step->payload_refs) {
        const auto it = payload_library.find(entry.second);
        if (it == payload_library.end()) {
            return fail_message(error, "payloads." + entry.first + " references unknown payload '" + entry.second + "'");
        }
        step->payloads[entry.first] = it->second;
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
    if (step->mode.empty()) {
        step->mode = defaults.mode;
    }
    if (!step->has_timeout && defaults.has_timeout) {
        step->timeout     = defaults.timeout;
        step->has_timeout = true;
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
    if (step->pregrasp_distance == 0.0) {
        step->pregrasp_distance = defaults.pregrasp_distance;
    }
    if (step->pregrasp_search_radius == 0.0) {
        step->pregrasp_search_radius = defaults.pregrasp_search_radius;
    }
    if (step->pregrasp_search_step == 0.0) {
        step->pregrasp_search_step = defaults.pregrasp_search_step;
    }
    if (step->places.empty()) {
        step->places = defaults.places;
    }
}


bool resolve_named_target(Step* step, const std::map<std::string, std::vector<double>>& points,
                          const std::map<std::string, std::vector<double>>& positions, std::string* error) {
    if (step->to.empty()) {
        return true;
    }
    if (step->type == "joint_move") {
        const auto it = points.find(step->to);
        if (it == points.end()) {
            std::vector<std::string> names;
            names.reserve(points.size());
            for (const auto& entry : points) {
                names.push_back(entry.first);
            }
            return fail_message(
                error, "references unknown point '" + step->to + "'; known points: " + join_strings(names));
        }
        step->target = it->second;
        step->to.clear();
        return true;
    }
    if (step->type == "pos_move") {
        const auto it = positions.find(step->to);
        if (it == positions.end()) {
            std::vector<std::string> names;
            names.reserve(positions.size());
            for (const auto& entry : positions) {
                names.push_back(entry.first);
            }
            return fail_message(
                error, "references unknown position '" + step->to + "'; known positions: " + join_strings(names));
        }
        step->position = it->second;
        step->to.clear();
        return true;
    }
    return true;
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
        if (!parse_position_move_section(
                root, &config->max_drift_deg, &config->axis_tolerance_deg, options_, error)) {
            return false;
        }
        if (!parse_box_move_section(root, &config->box_move, error)) {
            return false;
        }
        if (!parse_pregrasp_section(root, &config->pregrasp, error)) {
            return false;
        }
        if (!parse_stack_section(root, &config->stack, error)) {
            return false;
        }
        if (!parse_joint_limits_section(root, options_.joints, &config->joint_limits, error)) {
            return false;
        }
        if (options_.debug_axis_tolerance_deg > 0.0) {
            config->axis_tolerance_deg = options_.debug_axis_tolerance_deg;
        }
    } catch (const std::exception& exception) {
        return fail_message(error, std::string("malformed task config: ") + exception.what());
    }
    return true;
}

bool TaskConfigLoader::load_entry_globals(const std::string& entry_path, TaskConfig* config,
                                          std::string* error) const {
    YAML::Node entry;
    if (!read_file(entry_path, &entry, error)) {
        return false;
    }
    if (!entry.IsMap()) {
        return fail_message(error, "task entry '" + entry_path + "' must be a mapping");
    }
    if (!entry["global_config"] || !entry["global_config"].IsScalar()) {
        return fail_message(error, "task entry '" + entry_path + "' requires a scalar 'global_config'");
    }

    const std::filesystem::path base_dir = std::filesystem::path(entry_path).parent_path();
    const std::filesystem::path global_path = base_dir / entry["global_config"].as<std::string>();

    YAML::Node global;
    if (!read_file(global_path.string(), &global, error)) {
        return false;
    }
    if (!load_globals(global, config, error)) {
        return false;
    }
    if (entry["payloads_config"]) {
        if (!entry["payloads_config"].IsScalar()) {
            return fail_message(error, "task entry '" + entry_path + "' has a non-scalar 'payloads_config'");
        }
        const std::filesystem::path payloads_path = base_dir / entry["payloads_config"].as<std::string>();
        return load_payloads(payloads_path.string(), config, error);
    }
    return true;
}

bool TaskConfigLoader::load_tasks(const std::string& entry_path, const StepRegistry& registry, TaskConfig* config,
                                  std::string* error) const {
    YAML::Node entry;
    if (!read_file(entry_path, &entry, error)) {
        return false;
    }
    if (!entry.IsMap()) {
        return fail_message(error, "task entry '" + entry_path + "' must be a mapping");
    }
    if (!entry["task_dir"] || !entry["task_dir"].IsScalar()) {
        return fail_message(error, "task entry '" + entry_path + "' requires a scalar 'task_dir'");
    }

    const std::filesystem::path base_dir = std::filesystem::path(entry_path).parent_path();
    const std::filesystem::path task_dir = base_dir / entry["task_dir"].as<std::string>();

    std::error_code ec;
    if (!std::filesystem::is_directory(task_dir, ec)) {
        return fail_message(error, "task directory '" + task_dir.string() + "' does not exist");
    }

    std::vector<std::filesystem::path> files;
    for (const auto& item : std::filesystem::directory_iterator(task_dir, ec)) {
        if (ec) {
            return fail_message(error, "cannot scan task directory '" + task_dir.string() + "': " + ec.message());
        }
        if (item.is_regular_file() && item.path().extension() == ".yaml") {
            files.push_back(item.path());
        }
    }
    std::sort(files.begin(), files.end());

    config->tasks.clear();
    for (const auto& file : files) {
        TaskDefinition task;
        std::string task_error;
        if (!load_task_file(file.string(), registry, config->payloads, &task, &task_error)) {
            return fail_message(error, task_error);
        }
        if (!config->tasks.emplace(task.name, std::move(task)).second) {
            return fail_message(error, "duplicate task name '" + task.name + "'");
        }
    }
    if (config->tasks.empty()) {
        return fail_message(error, "task directory '" + task_dir.string() + "' contains no task YAML files");
    }
    return true;
}

bool TaskConfigLoader::load_entry(const std::string& entry_path, const StepRegistry& registry, TaskConfig* config,
                                  std::string* error) const {
    if (!load_entry_globals(entry_path, config, error)) {
        return false;
    }
    return load_tasks(entry_path, registry, config, error);
}

bool TaskConfigLoader::load_task_file(const std::string& path, const StepRegistry& registry,
                                      const std::map<std::string, PayloadSpec>& payload_library,
                                      TaskDefinition* task, std::string* error) const {
    if (task == nullptr) {
        return fail_message(error, "internal error: null TaskDefinition");
    }
    YAML::Node root;
    if (!read_file(path, &root, error)) {
        return false;
    }
    if (!root.IsMap()) {
        return fail_message(error, "task file '" + path + "' must be a mapping");
    }
    if (!root["name"] || !root["name"].IsScalar()) {
        return fail_message(error, "task file '" + path + "' requires a scalar 'name'");
    }

    task->name        = root["name"].as<std::string>();
    task->source_path = path;
    const std::string file_stem = std::filesystem::path(path).stem().string();
    if (task->name != file_stem) {
        return fail_message(
            error, "task file '" + path + "' declares name '" + task->name + "' but the file is named '"
                       + file_stem + "'");
    }
    if (root["description"] && root["description"].IsScalar()) {
        task->description = root["description"].as<std::string>();
    }

    std::map<std::string, std::vector<double>> points;
    std::map<std::string, std::vector<double>> positions;
    if (!parse_points_section(root, &points, error)) {
        return false;
    }
    if (!parse_positions_section(root, &positions, error)) {
        return false;
    }
    task->targets.points    = points;
    task->targets.positions = positions;

    std::map<std::string, Step> defaults_cache;
    std::map<std::string, bool> defaults_found;

    const auto parse_step_node = [&](const YAML::Node& node, const std::string& label, Step* step) -> bool {
        std::string step_error;
        if (!parse_step(node, registry, step, &step_error)) {
            return fail_message(error, label + ": " + step_error);
        }
        if (!resolve_named_target(step, points, positions, &step_error)) {
            return fail_message(error, label + ": " + step_error);
        }
        if (!resolve_step_payload(step, payload_library, &step_error)) {
            return fail_message(error, label + ": " + step_error);
        }

        if (defaults_found.find(step->type) == defaults_found.end()) {
            Step defaults;
            bool found = false;
            std::string defaults_error;
            if (!load_step_defaults(step->type, registry, &defaults, &found, &defaults_error)) {
                return fail_message(error, defaults_error);
            }
            defaults_cache[step->type] = std::move(defaults);
            defaults_found[step->type] = found;
        }
        if (defaults_found[step->type]) {
            merge_step_defaults(step, defaults_cache[step->type]);
        }
        if (step->type == "box_move" && !step->has_tolerance && options_.debug_box_tolerance > 0.0) {
            step->tolerance = options_.debug_box_tolerance;
        }

        const StepHandler* handler = registry.find(step->type);
        if (handler == nullptr) {
            return fail_message(error, label + ": no handler registered");
        }
        if (!handler->validate(step, &step_error)) {
            return fail_message(error, label + ": " + step_error);
        }

        const StepDescriptor descriptor = registry.descriptor(step->type);
        if (descriptor.max_tolerance > 0.0) {
            double cap = descriptor.max_tolerance;
            if (step->type == "box_move" && options_.debug_box_tolerance > 0.0) {
                cap = std::max(cap, options_.debug_box_tolerance);
            }
            if (step->tolerance > cap + 1e-12) {
                return fail_message(
                    error, label + ": tolerance " + std::to_string(step->tolerance)
                               + " exceeds the safety limit " + std::to_string(cap));
            }
        }
        if (step->max_drift_deg > options_.max_drift_deg + 1e-12) {
            return fail_message(
                error, label + ": max_drift_deg " + std::to_string(step->max_drift_deg)
                           + " exceeds the safety limit " + std::to_string(options_.max_drift_deg));
        }
        return true;
    };

    if (root["loop"]) {
        const YAML::Node& loop = root["loop"];
        if (!loop.IsMap()) {
            return fail_message(error, "task '" + task->name + "' 'loop' must be a mapping");
        }
        for (const auto& entry : loop) {
            if (!entry.first.IsScalar()) {
                return fail_message(error, "task '" + task->name + "' loop fields must be scalar keys");
            }
            const std::string key = entry.first.as<std::string>();
            if (key != "until_flag" && key != "on_error") {
                return fail_message(error, "task '" + task->name + "' loop has unknown field '" + key + "'");
            }
        }
        if (!loop["until_flag"] || !loop["until_flag"].IsScalar()) {
            return fail_message(error, "task '" + task->name + "' loop requires a scalar 'until_flag'");
        }
        task->loop.until_flag = loop["until_flag"].as<std::string>();
        if (task->loop.until_flag.empty()) {
            return fail_message(error, "task '" + task->name + "' loop 'until_flag' must not be empty");
        }
        if (loop["on_error"]) {
            const YAML::Node& on_error = loop["on_error"];
            if (!on_error.IsMap()) {
                return fail_message(error, "task '" + task->name + "' loop.on_error must be a mapping");
            }
            for (const auto& entry : on_error) {
                if (!entry.first.IsScalar()) {
                    return fail_message(error, "task '" + task->name + "' loop.on_error fields must be scalar keys");
                }
                const std::string key = entry.first.as<std::string>();
                if (key != "continue" && key != "steps") {
                    return fail_message(
                        error, "task '" + task->name + "' loop.on_error has unknown field '" + key + "'");
                }
            }
            if (on_error["continue"]) {
                if (!on_error["continue"].IsScalar()) {
                    return fail_message(
                        error, "task '" + task->name + "' loop.on_error.continue must be a boolean");
                }
                task->loop.continue_on_error = on_error["continue"].as<bool>();
            }
            if (on_error["steps"]) {
                if (!task->loop.continue_on_error) {
                    return fail_message(
                        error, "task '" + task->name + "' loop.on_error.steps requires 'continue: true'");
                }
                if (!on_error["steps"].IsSequence()) {
                    return fail_message(
                        error, "task '" + task->name + "' loop.on_error.steps must be a list");
                }
                const YAML::Node& recovery_steps = on_error["steps"];
                task->loop.recovery_steps.reserve(recovery_steps.size());
                for (std::size_t i = 0; i < recovery_steps.size(); ++i) {
                    Step step;
                    const std::string label =
                        "task '" + task->name + "' loop.on_error.step #" + std::to_string(i + 1);
                    if (!parse_step_node(recovery_steps[i], label, &step)) {
                        return false;
                    }
                    task->loop.recovery_steps.push_back(std::move(step));
                }
            }
        }
    }

    if (!root["steps"] || !root["steps"].IsSequence() || root["steps"].size() == 0) {
        return fail_message(error, "task '" + task->name + "' must have a non-empty 'steps' list");
    }

    const YAML::Node& steps = root["steps"];
    task->steps.reserve(steps.size());
    for (std::size_t i = 0; i < steps.size(); ++i) {
        Step step;
        const std::string label = "task '" + task->name + "' step #" + std::to_string(i + 1);
        if (!parse_step_node(steps[i], label, &step)) {
            return false;
        }
        task->steps.push_back(std::move(step));
    }

    if (root["post_steps"]) {
        if (!root["post_steps"].IsSequence()) {
            return fail_message(error, "task '" + task->name + "' 'post_steps' must be a list");
        }
        const YAML::Node& post_steps = root["post_steps"];
        task->post_steps.reserve(post_steps.size());
        for (std::size_t i = 0; i < post_steps.size(); ++i) {
            Step step;
            const std::string label = "task '" + task->name + "' post_step #" + std::to_string(i + 1);
            if (!parse_step_node(post_steps[i], label, &step)) {
                return false;
            }
            task->post_steps.push_back(std::move(step));
        }
    }
    return true;
}

bool TaskConfigLoader::load_payloads(const std::string& path, TaskConfig* config, std::string* error) const {
    if (config == nullptr) {
        return fail_message(error, "internal error: null TaskConfig");
    }
    YAML::Node root;
    if (!read_file(path, &root, error)) {
        return false;
    }
    if (!root.IsMap()) {
        return fail_message(error, "payload library '" + path + "' must be a mapping");
    }
    try {
        return parse_payload_library(root, &config->payloads, error);
    } catch (const std::exception& exception) {
        return fail_message(error, "malformed payload library '" + path + "': " + exception.what());
    }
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