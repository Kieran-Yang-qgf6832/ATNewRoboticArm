#include "task_manager/payload_types.hpp"

#include <cmath>
#include <cstddef>
#include <string>

namespace {

bool fail_message(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

bool read_three(const YAML::Node& node, const std::string& context, const char* key, std::array<double, 3>* values,
                bool positive, std::string* error) {
    if (!node.IsSequence() || node.size() != 3) {
        return fail_message(error, context + "." + key + " must be a list of 3 numbers");
    }
    for (std::size_t i = 0; i < 3; ++i) {
        if (!node[i].IsScalar()) {
            return fail_message(error, context + "." + key + " must contain numbers");
        }
        const double value = node[i].as<double>();
        if (!std::isfinite(value)) {
            return fail_message(error, context + "." + key + " contains a non-finite value");
        }
        if (positive ? !(value > 0.0) : std::fabs(value) > 0.5) {
            return fail_message(
                error, context + "." + key
                           + (positive ? " entries must be positive" : " entries must be within [-0.5, 0.5] m"));
        }
        (*values)[i] = value;
    }
    return true;
}

bool check_limits(const PayloadSpec& payload, const std::string& context, std::string* error) {
    if (!(payload.mass > 0.0) || payload.mass > 2.0) {
        return fail_message(error, context + ".mass must be within (0, 2] kg");
    }
    for (std::size_t i = 0; i < 3; ++i) {
        if (!(payload.size[i] >= 0.001) || payload.size[i] > 0.5) {
            return fail_message(error, context + ".size entries must be within [0.001, 0.5] m");
        }
        if (!std::isfinite(payload.offset[i]) || std::fabs(payload.offset[i]) > 0.5) {
            return fail_message(error, context + ".offset entries must be within [-0.5, 0.5] m");
        }
    }
    if (!std::isfinite(payload.yaw)) {
        return fail_message(error, context + ".yaw must be finite");
    }
    return true;
}

} // namespace

bool parse_payload_yaml(const YAML::Node& node, const std::string& context, PayloadSpec* payload,
                        std::string* error) {
    if (payload == nullptr) {
        return fail_message(error, "internal error: null payload output");
    }
    if (!node.IsMap()) {
        return fail_message(error, context + " must be a mapping with mass/size/offset/yaw");
    }
    for (const auto& entry : node) {
        if (!entry.first.IsScalar()) {
            return fail_message(error, context + " fields must be scalar keys");
        }
        const std::string key = entry.first.as<std::string>();
        if (key != "mass" && key != "size" && key != "offset" && key != "yaw") {
            return fail_message(error, context + " has unknown field '" + key + "'");
        }
    }
    if (!node["mass"] || !node["mass"].IsScalar()) {
        return fail_message(error, context + ".mass is required");
    }
    if (!node["size"]) {
        return fail_message(error, context + ".size is required");
    }

    PayloadSpec parsed;
    parsed.mass = node["mass"].as<double>();
    if (!read_three(node["size"], context, "size", &parsed.size, true, error)) {
        return false;
    }
    if (node["offset"]) {
        if (!read_three(node["offset"], context, "offset", &parsed.offset, false, error)) {
            return false;
        }
    }
    if (node["yaw"]) {
        if (!node["yaw"].IsScalar()) {
            return fail_message(error, context + ".yaw must be a number");
        }
        parsed.yaw = node["yaw"].as<double>();
    }
    if (!check_limits(parsed, context, error)) {
        return false;
    }
    parsed.valid = true;
    *payload = parsed;
    return true;
}