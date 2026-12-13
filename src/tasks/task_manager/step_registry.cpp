#include "task_manager/step_registry.hpp"

#include <utility>

namespace {

void set_error(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
}

} // namespace

bool StepRegistry::add(std::unique_ptr<StepHandler> handler, std::string* error) {
    if (!handler) {
        set_error(error, "internal error: null step handler");
        return false;
    }

    const StepDescriptor& descriptor = handler->descriptor();
    if (descriptor.type.empty()) {
        set_error(error, "step handler has an empty type name");
        return false;
    }

    const auto existing = handlers_.find(descriptor.type);
    if (existing != handlers_.end()) {
        set_error(error, "duplicate step handler for type '" + descriptor.type + "'");
        return false;
    }

    handlers_.emplace(descriptor.type, std::move(handler));
    return true;
}

StepHandler* StepRegistry::find(const std::string& type) {
    const auto it = handlers_.find(type);
    return it == handlers_.end() ? nullptr : it->second.get();
}

const StepHandler* StepRegistry::find(const std::string& type) const {
    const auto it = handlers_.find(type);
    return it == handlers_.end() ? nullptr : it->second.get();
}

bool StepRegistry::contains(const std::string& type) const {
    return handlers_.find(type) != handlers_.end();
}

StepDescriptor StepRegistry::descriptor(const std::string& type) const {
    const StepHandler* handler = find(type);
    if (handler == nullptr) {
        return {};
    }
    StepDescriptor result = handler->descriptor();
    result.known = true;
    return result;
}

std::vector<std::string> StepRegistry::known_types() const {
    std::vector<std::string> names;
    names.reserve(handlers_.size());
    for (const auto& entry : handlers_) {
        names.push_back(entry.first);
    }
    return names;
}