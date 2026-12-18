#include "task_manager/step_types.hpp"

#include <algorithm>
#include <cstddef>
#include <exception>
#include <functional>
#include <string>
#include <utility>
#include <vector>

#include "task_manager/step_registry.hpp"

namespace {

bool field_is_allowed(const StepDescriptor& descriptor, const std::string& key) {
    if (key == "type" || key == "payload") {
        return true;
    }
    return std::find(descriptor.allowed_fields.begin(), descriptor.allowed_fields.end(), key)
           != descriptor.allowed_fields.end();
}

std::string join_names(const std::vector<std::string>& names) {
    std::string text;
    for (const auto& name : names) {
        text += (text.empty() ? "" : ", ") + name;
    }
    return text;
}

bool parse_step_impl(const YAML::Node& node, const std::function<StepDescriptor(const std::string&)>& lookup,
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

        const StepDescriptor spec = lookup(step->type);
        if (!spec.known) {
            return fail("unknown step type '" + step->type + "'; known types: " + join_names(known_names));
        }

        for (const auto& field : node) {
            if (!field.first.IsScalar()) {
                return fail("step fields must be scalar keys");
            }
            const std::string key = field.first.as<std::string>();
            if (!field_is_allowed(spec, key)) {
                return fail("unknown field '" + key + "' in step of type '" + step->type + "'");
            }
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
            step->tolerance     = node["tolerance"].as<double>();
            step->has_tolerance = true;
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
        if (node["mode"]) {
            if (!node["mode"].IsScalar()) {
                return fail("'mode' must be a string");
            }
            step->mode = node["mode"].as<std::string>();
        }
        if (node["timeout"]) {
            if (!node["timeout"].IsScalar()) {
                return fail("'timeout' must be a number");
            }
            step->timeout     = node["timeout"].as<double>();
            step->has_timeout = true;
            if (step->timeout < 0.0) {
                return fail("'timeout' must be non-negative");
            }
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
        if (node["use_cached_snapshot"]) {
            if (!node["use_cached_snapshot"].IsScalar()) {
                return fail("'use_cached_snapshot' must be a boolean");
            }
            step->use_cached_snapshot = node["use_cached_snapshot"].as<bool>();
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
        if (node["places"]) {
            const YAML::Node& places = node["places"];
            if (!places.IsMap()) {
                return fail("'places' must be a mapping of category -> list of place poses");
            }
            for (const auto& category_entry : places) {
                if (!category_entry.first.IsScalar()) {
                    return fail("'places' category keys must be strings");
                }
                const std::string category = category_entry.first.as<std::string>();
                const YAML::Node& entries  = category_entry.second;
                if (!entries.IsSequence() || entries.size() == 0) {
                    return fail("'places." + category + "' must be a non-empty list of place poses");
                }
                std::vector<PlacePose> parsed;
                parsed.reserve(entries.size());
                for (std::size_t i = 0; i < entries.size(); ++i) {
                    const YAML::Node& entry = entries[i];
                    if (!entry.IsMap()) {
                        return fail("'places." + category + "[" + std::to_string(i) + "]' must be a mapping");
                    }
                    for (const auto& field : entry) {
                        const std::string key = field.first.as<std::string>();
                        if (key != "above" && key != "descend" && key != "grasp" && key != "transfer"
                            && key != "payload" && key != "lift") {
                            return fail("unknown field 'places." + category + "[" + std::to_string(i)
                                        + "]." + key + "'");
                        }
                    }
                    if (!entry["above"] || !entry["above"].IsSequence()) {
                        return fail("'places." + category + "[" + std::to_string(i)
                                    + "].above' must be a list of joint angles");
                    }
                    PlacePose pose;
                    pose.above = entry["above"].as<std::vector<double>>();
                    if (pose.above.empty()) {
                        return fail("'places." + category + "[" + std::to_string(i)
                                    + "].above' must not be empty");
                    }
                    for (const double value : pose.above) {
                        if (!std::isfinite(value)) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].above' contains a non-finite value");
                        }
                    }
                    if (step->type == "place_back" && !entry["descend"]) {
                        return fail("'places." + category + "[" + std::to_string(i)
                                    + "].descend' is required for place_back");
                    }
                    if (entry["descend"]) {
                        if (!entry["descend"].IsScalar()) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].descend' must be a number");
                        }
                        pose.descend = entry["descend"].as<double>();
                        if (!std::isfinite(pose.descend) || pose.descend < 0.0) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].descend' must be a finite non-negative number");
                        }
                    }
                    if (entry["grasp"]) {
                        if (!entry["grasp"].IsSequence()) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].grasp' must be a list of joint angles");
                        }
                        pose.grasp = entry["grasp"].as<std::vector<double>>();
                        for (const double value : pose.grasp) {
                            if (!std::isfinite(value)) {
                                return fail("'places." + category + "[" + std::to_string(i)
                                            + "].grasp' contains a non-finite value");
                            }
                        }
                    }
                    if (entry["transfer"]) {
                        if (!entry["transfer"].IsSequence()) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].transfer' must be a list of joint angles");
                        }
                        pose.transfer = entry["transfer"].as<std::vector<double>>();
                        for (const double value : pose.transfer) {
                            if (!std::isfinite(value)) {
                                return fail("'places." + category + "[" + std::to_string(i)
                                            + "].transfer' contains a non-finite value");
                            }
                        }
                    }
                    if (entry["payload"]) {
                        if (!entry["payload"].IsScalar()) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].payload' must be a string");
                        }
                        pose.payload = entry["payload"].as<std::string>();
                    }
                    if (entry["lift"]) {
                        if (!entry["lift"].IsScalar()) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].lift' must be a number");
                        }
                        pose.lift = entry["lift"].as<double>();
                        if (!std::isfinite(pose.lift) || pose.lift < 0.0) {
                            return fail("'places." + category + "[" + std::to_string(i)
                                        + "].lift' must be a finite non-negative number");
                        }
                    }
                    parsed.push_back(std::move(pose));
                }
                step->places[category] = std::move(parsed);
            }
        }
        if (node["payload"]) {
            const YAML::Node& payload = node["payload"];
            if (payload.IsScalar()) {
                step->payload_ref = payload.as<std::string>();
                if (step->payload_ref.empty()) {
                    return fail("'payload' reference must not be empty");
                }
            } else if (payload.IsMap()) {
                PayloadSpec parsed;
                std::string payload_error;
                if (!parse_payload_yaml(payload, "'payload'", &parsed, &payload_error)) {
                    return fail(payload_error);
                }
                step->payload     = parsed;
                step->has_payload = true;
            } else {
                return fail("'payload' must be a name or a mapping with mass/size/offset/yaw");
            }
        }
        if (node["payloads"]) {
            const YAML::Node& payloads = node["payloads"];
            if (!payloads.IsMap()) {
                return fail("'payloads' must be a mapping of category -> payload name");
            }
            for (const auto& entry : payloads) {
                if (!entry.first.IsScalar() || !entry.second.IsScalar()) {
                    return fail("'payloads' must map category names to payload names");
                }
                const std::string category = entry.first.as<std::string>();
                const std::string name     = entry.second.as<std::string>();
                if (category.empty() || name.empty()) {
                    return fail("'payloads' category and payload names must not be empty");
                }
                step->payload_refs[category] = name;
            }
        }
    } catch (const std::exception& exception) {
        return fail(std::string("malformed step: ") + exception.what());
    }

    return true;
}

} // namespace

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
