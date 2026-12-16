#include <gtest/gtest.h>

#include <string>
#include <utility>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "task_manager/step_registry.hpp"

#include "fakes.hpp"

namespace {

StepRegistry make_registry() {
    StepRegistry registry;
    std::string error;
    const auto add = [&](StepDescriptor descriptor) {
        const bool ok = registry.add(std::make_unique<FakeDescriptorHandler>(std::move(descriptor)), &error);
        EXPECT_TRUE(ok) << error;
    };
    add(StepDescriptor{true, "wait", false, true, nullptr, 0.0, {"duration", "tolerance"}});
    add(StepDescriptor{true, "idel", false, false, "idel", 0.0, {"duration", "tolerance"}});
    add(StepDescriptor{true, "joint_move", false, true, "joint_traj", 0.05,
                       {"duration", "tolerance", "to", "target", "offset", "waypoints", "position", "orientation",
                        "frame", "tool_offset", "action", "ui", "max_drift_deg"}});
    add(StepDescriptor{true, "box_pregrasp", false, false, "joint_traj", 0.05,
                       {"duration", "tolerance", "frame", "tool_offset", "offset", "pregrasp_distance",
                        "pregrasp_search_radius", "pregrasp_search_step"}});
    add(StepDescriptor{true, "box_move", false, true, "cart_traj", 0.10,
                       {"duration", "tolerance", "frame", "use_cached_snapshot", "tool_offset", "offset",
                        "orientation"}});
    add(StepDescriptor{true, "box_look", false, false, nullptr, 0.0,
                       {"duration", "tolerance", "frame"}});
    add(StepDescriptor{true, "place_back", false, false, nullptr, 0.05, {"duration", "tolerance", "places"}});
    return registry;
}

struct ParseCase {
    std::string name;
    std::string yaml;
    bool expect_ok;
    std::string error_substring;
};

} // namespace

TEST(ParseStep, TableDrivenSyntaxAndWhitelist) {
    const StepRegistry registry = make_registry();
    const std::vector<ParseCase> cases = {
        {"valid wait", "{type: wait, duration: 1.0}", true, ""},
        {"valid wait with tolerance", "{type: wait, duration: 1.0, tolerance: 0.01}", true, ""},
        {"missing type", "{duration: 1.0}", false, "missing"},
        {"non-map", "[1, 2]", false, "mapping"},
        {"unknown field", "{type: wait, duration: 1.0, foo: 1}", false, "unknown field 'foo'"},
        {"unknown type", "{type: other, duration: 1.0}", false, "unknown step type"},
        {"missing duration", "{type: wait}", false, "requires a positive 'duration'"},
        {"zero duration", "{type: wait, duration: 0.0}", false, "requires a positive 'duration'"},
        {"negative tolerance", "{type: wait, duration: 1.0, tolerance: -1.0}", false, "non-negative"},
        {"non scalar duration", "{type: wait, duration: [1.0]}", false, "must be a number"},
        {"non sequence target", "{type: joint_move, duration: 1.0, target: 1.0}", false, "'target' must be a list"},
        {"bad waypoints", "{type: joint_move, duration: 1.0, waypoints: [1.0]}", false, "waypoints[0]"},
        {"non bool ui", "{type: joint_move, duration: 1.0, ui: 3}", false, "malformed step"},
        {"box_pregrasp overrides", "{type: box_pregrasp, pregrasp_distance: 0.12}", true, ""},
        {"pregrasp field on other type", "{type: joint_move, pregrasp_distance: 0.12}", false,
         "unknown field 'pregrasp_distance'"},
        {"negative pregrasp distance", "{type: box_pregrasp, pregrasp_distance: -0.1}", false, "non-negative"},
        {"valid place_back places", "{type: place_back, places: {big: [{above: [0, 1, 2, 3, 4], descend: 0.05}]}}",
         true, ""},
        {"box_move cached snapshot", "{type: box_move, duration: 1.0, use_cached_snapshot: true}", true, ""},
        {"box_move custom orientation",
         "{type: box_move, duration: 1.0, orientation: [0.0, -0.7071068, 0.0, 0.7071068]}", true, ""},
        {"box_look frame", "{type: box_look, frame: target_face_big}", true, ""},
        {"box_look unknown field", "{type: box_look, frame: target_face_big, offset: [0, 0, 0]}", false,
         "unknown field 'offset'"},
        {"bad place_back places", "{type: place_back, places: {big: [{above: [0, 1, 2, 3, 4]}]}}", false, "descend"},
        {"malformed yaml", "{type: wait, duration: 1.0", false, "malformed"},
    };

    for (const ParseCase& test : cases) {
        SCOPED_TRACE(test.name);
        Step step;
        std::string error;
        bool ok = false;
        try {
            const YAML::Node node = YAML::Load(test.yaml);
            ok                    = parse_step(node, registry, &step, &error);
        } catch (const std::exception&) {
            ok    = false;
            error = "malformed yaml";
        }
        EXPECT_EQ(ok, test.expect_ok) << error;
        if (!test.expect_ok && !test.error_substring.empty()) {
            EXPECT_NE(error.find(test.error_substring), std::string::npos) << error;
        }
    }
}

TEST(ParseStep, ParsesAllScalarAndSequenceFields) {
    const StepRegistry registry = make_registry();
    const YAML::Node node = YAML::Load(
        "{type: joint_move, duration: 1.5, tolerance: 0.02, to: ready, target: [0, 1, 2, 3, 4], "
        "offset: [1, 2, 3], waypoints: [[1, 2, 3, 4, 5]], position: [0.1, 0.2, 0.3], "
        "orientation: [0, 0, 0, 1], frame: target_face, tool_offset: 0.01, action: suck, ui: true, "
        "max_drift_deg: 2.0}");
    Step step;
    std::string error;
    ASSERT_TRUE(parse_step(node, registry, &step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.duration, 1.5);
    EXPECT_DOUBLE_EQ(step.tolerance, 0.02);
    EXPECT_EQ(step.to, "ready");
    EXPECT_EQ(step.target.size(), 5U);
    EXPECT_EQ(step.offset.size(), 3U);
    EXPECT_EQ(step.waypoints.size(), 1U);
    EXPECT_EQ(step.position.size(), 3U);
    EXPECT_EQ(step.orientation.size(), 4U);
    EXPECT_EQ(step.frame, "target_face");
    EXPECT_TRUE(step.has_tool_offset);
    EXPECT_EQ(step.action, "suck");
    EXPECT_TRUE(step.ui);
    EXPECT_DOUBLE_EQ(step.max_drift_deg, 2.0);
}

TEST(ParseStep, ParsesPlaceBackPlaces) {
    const StepRegistry registry = make_registry();
    const YAML::Node node = YAML::Load(
        "{type: place_back, duration: 8.0, tolerance: 0.05, places: {big: [{above: [0, 1, 2, 3, 4], "
        "descend: 0.05}, {above: [5, 6, 7, 8, 9], descend: 0.061}], sky: [{above: [1, 2, 3, 4, 5], "
        "descend: 0.10}]}}");
    Step step;
    std::string error;
    ASSERT_TRUE(parse_step(node, registry, &step, &error)) << error;
    ASSERT_EQ(step.places.count("big"), 1U);
    ASSERT_EQ(step.places.at("big").size(), 2U);
    EXPECT_DOUBLE_EQ(step.places.at("big")[0].descend, 0.05);
    EXPECT_DOUBLE_EQ(step.places.at("big")[1].above[3], 8.0);
    ASSERT_EQ(step.places.at("sky").size(), 1U);
}

TEST(ParseStep, DefaultsMayOmitRequiredDuration) {
    const StepRegistry registry = make_registry();
    const YAML::Node node      = YAML::Load("{type: joint_move, tolerance: 0.01}");
    Step step;
    std::string error;
    EXPECT_TRUE(parse_step_defaults(node, registry, &step, &error)) << error;
    EXPECT_DOUBLE_EQ(step.tolerance, 0.01);
    EXPECT_DOUBLE_EQ(step.duration, 0.0);
}