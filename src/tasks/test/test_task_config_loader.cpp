#include <gtest/gtest.h>

#include <unistd.h>

#include <filesystem>
#include <fstream>
#include <memory>
#include <string>
#include <utility>
#include <vector>

#include "task_manager/task_config_loader.hpp"
#include "task_manager/step_registry.hpp"

#include "fakes.hpp"

namespace {

class TempDir {
public:
    TempDir() {
        path_ = std::filesystem::temp_directory_path() / ("tasks_loader_test_" + std::to_string(::getpid()));
        std::filesystem::remove_all(path_);
        std::filesystem::create_directories(path_ / "config");
        std::filesystem::create_directories(path_ / "tasks");
    }

    ~TempDir() { std::filesystem::remove_all(path_); }

    const std::filesystem::path& path() const { return path_; }

    void write(const std::filesystem::path& relative, const std::string& content) const {
        std::ofstream stream(path_ / relative);
        ASSERT_TRUE(stream.good()) << "cannot write " << relative;
        stream << content;
    }

private:
    std::filesystem::path path_;
};

StepRegistry make_registry() {
    StepRegistry registry;
    std::string error;
    const auto add = [&](StepDescriptor descriptor) {
        EXPECT_TRUE(registry.add(std::make_unique<FakeDescriptorHandler>(std::move(descriptor)), &error)) << error;
    };
    add(StepDescriptor{true, "wait", false, true, nullptr, 0.0, {"duration", "tolerance"}});
    add(StepDescriptor{true, "joint_move", false, true, "joint_traj", 0.05,
                       {"duration", "tolerance", "to", "target"}});
    add(StepDescriptor{true, "box_move", false, true, "cart_traj", 0.10,
                       {"duration", "tolerance", "frame", "tool_offset", "offset"}});
    add(StepDescriptor{true, "tool", false, false, nullptr, 0.0, {"duration", "tolerance", "action"}});
    add(StepDescriptor{true, "idel", false, false, "idel", 0.0, {"duration", "tolerance"}});
    add(StepDescriptor{true, "place_back", false, false, nullptr, 0.05, {"duration", "tolerance", "places"}});
    add(StepDescriptor{true, "handover_select", false, false, nullptr, 0.0, {"duration", "tolerance", "payloads"}});
    return registry;
}

void write_entry(const TempDir& dir, const std::string& task_dir = "../tasks") {
    dir.write("config/tasks.yaml",
              "arm_type: test\n"
              "global_config: global.yaml\n"
              "task_dir: " + task_dir + "\n");
    dir.write("config/global.yaml",
              "tool: {name: suction, on: suck, off: release}\n"
              "position_move: {max_drift_deg: 10.0, axis_tolerance_deg: 5.0}\n"
              "box_move: {frame: target_face, tool_offset: 0.039, target_timeout: 5.0, max_age: 0.5}\n"
              "joint_limits:\n"
              "  max_step_rad: 1.0\n"
              "  joints:\n"
              "    joint1: {min: -1.0, max: 1.0}\n"
              "    joint2: {min: -1.0, max: 1.0}\n"
              "    joint3: {min: -1.0, max: 1.0}\n"
              "    joint4: {min: -1.0, max: 1.0}\n"
              "    joint5: {min: -1.0, max: 1.0}\n");
}

TaskConfigLoader make_loader(double debug_box_tolerance = 0.0) {
    TaskConfigLoaderOptions options;
    options.joints = {"joint1", "joint2", "joint3", "joint4", "joint5"};
    options.debug_box_tolerance = debug_box_tolerance;
    return TaskConfigLoader(std::move(options));
}

} // namespace

TEST(TaskConfigLoader, LoadsOneTaskPerFileAndResolvesPoints) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/demo.yaml",
              "name: demo\n"
              "description: demo task\n"
              "points:\n"
              "  ready: [0.0, 1.0, 2.0, 3.0, 4.0]\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0}\n"
              "  - {type: joint_move, to: ready, duration: 1.0}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    ASSERT_TRUE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error))
        << error;
    ASSERT_EQ(config.tasks.size(), 1U);
    const TaskDefinition& task = config.tasks.at("demo");
    ASSERT_EQ(task.steps.size(), 2U);
    EXPECT_EQ(task.steps[1].target, std::vector<double>({0.0, 1.0, 2.0, 3.0, 4.0}));
    EXPECT_TRUE(task.steps[1].to.empty());
    ASSERT_EQ(task.targets.points.count("ready"), 1U);
    EXPECT_EQ(task.targets.points.at("ready"), std::vector<double>({0.0, 1.0, 2.0, 3.0, 4.0}));
}

TEST(TaskConfigLoader, RejectsUnknownPoint) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/bad.yaml",
              "name: bad\n"
              "steps:\n"
              "  - {type: joint_move, to: missing, duration: 1.0}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    EXPECT_FALSE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("unknown point 'missing'"), std::string::npos) << error;
}

TEST(TaskConfigLoader, RejectsUnknownFieldAndFileMismatch) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/bad.yaml",
              "name: bad\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0, foo: 1}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    EXPECT_FALSE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("unknown field 'foo'"), std::string::npos) << error;

    dir.write("tasks/bad.yaml",
              "name: other\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0}\n");
    EXPECT_FALSE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("declares name 'other'"), std::string::npos) << error;
}

TEST(TaskConfigLoader, EnforcesSafetyToleranceCapAndAllowsDebugOverride) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/box.yaml",
              "name: box\n"
              "steps:\n"
              "  - {type: box_move, duration: 1.0, tolerance: 0.2}\n");
    TaskConfig config;
    std::string error;
    TaskConfigLoader strict_loader = make_loader();
    EXPECT_FALSE(strict_loader.load_entry(
        (dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("exceeds the safety limit"), std::string::npos) << error;

    TaskConfigLoader debug_loader = make_loader(0.2);
    ASSERT_TRUE(debug_loader.load_entry(
        (dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error))
        << error;
    EXPECT_DOUBLE_EQ(config.tasks.at("box").steps.front().tolerance, 0.2);
}

TEST(TaskConfigLoader, LoadsLoopAndRecoverySteps) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/loop_task.yaml",
              "name: loop_task\n"
              "points:\n"
              "  ready: [0.0, 1.0, 2.0, 3.0, 4.0]\n"
              "loop:\n"
              "  until_flag: handover.quit\n"
              "  on_error:\n"
              "    continue: true\n"
              "    steps:\n"
              "      - {type: tool, action: release}\n"
              "      - {type: idel}\n"
              "      - {type: joint_move, to: ready, duration: 1.0}\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    ASSERT_TRUE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error))
        << error;
    const TaskDefinition& task = config.tasks.at("loop_task");
    EXPECT_EQ(task.loop.until_flag, "handover.quit");
    EXPECT_TRUE(task.loop.continue_on_error);
    ASSERT_EQ(task.loop.recovery_steps.size(), 3U);
    EXPECT_EQ(task.loop.recovery_steps[2].target, std::vector<double>({0.0, 1.0, 2.0, 3.0, 4.0}));
}

TEST(TaskConfigLoader, RejectsLoopWithoutUntilFlag) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/bad_loop.yaml",
              "name: bad_loop\n"
              "loop:\n"
              "  on_error: {continue: true}\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    EXPECT_FALSE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("until_flag"), std::string::npos) << error;
}

TEST(TaskConfigLoader, RejectsDuplicateTaskNames) {
    TempDir dir;
    write_entry(dir);
    dir.write("tasks/a.yaml",
              "name: a\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0}\n");
    dir.write("tasks/subdir_copy.yaml",
              "name: a\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    EXPECT_FALSE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("declares name 'a' but the file is named 'subdir_copy'"), std::string::npos) << error;
}
TEST(TaskConfigLoader, ResolvesNamedPayloadsAndHandoverMapping) {
    TempDir dir;
    dir.write("config/tasks.yaml",
              "arm_type: test\n"
              "global_config: global.yaml\n"
              "payloads_config: payloads.yaml\n"
              "task_dir: ../tasks\n");
    dir.write("config/global.yaml", "tool: {name: suction, on: suck, off: release}\n");
    dir.write("config/payloads.yaml",
              "payloads:\n"
              "  big: {mass: 0.3, size: [0.35, 0.35, 0.35], offset: [0.0, 0.0, -0.216]}\n"
              "  sky: {mass: 0.2, size: [0.2, 0.2, 0.1], offset: [0.0, 0.0, -0.14]}\n");
    dir.write("tasks/demo.yaml",
              "name: demo\n"
              "steps:\n"
              "  - {type: handover_select, payloads: {big: big, sky: sky}}\n"
              "  - {type: wait, duration: 1.0, payload: sky}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    ASSERT_TRUE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error))
        << error;
    const TaskDefinition& task = config.tasks.at("demo");
    ASSERT_EQ(task.steps.size(), 2U);
    EXPECT_DOUBLE_EQ(task.steps[0].payloads.at("big").mass, 0.3);
    EXPECT_DOUBLE_EQ(task.steps[0].payloads.at("sky").mass, 0.2);
    EXPECT_TRUE(task.steps[1].has_payload);
    EXPECT_DOUBLE_EQ(task.steps[1].payload.mass, 0.2);
}

TEST(TaskConfigLoader, RejectsUnknownPayloadReference) {
    TempDir dir;
    dir.write("config/tasks.yaml",
              "arm_type: test\n"
              "global_config: global.yaml\n"
              "payloads_config: payloads.yaml\n"
              "task_dir: ../tasks\n");
    dir.write("config/global.yaml", "tool: {name: suction, on: suck, off: release}\n");
    dir.write("config/payloads.yaml", "payloads: {}\n");
    dir.write("tasks/demo.yaml",
              "name: demo\n"
              "steps:\n"
              "  - {type: wait, duration: 1.0, payload: missing}\n");
    TaskConfigLoader loader = make_loader();
    TaskConfig config;
    std::string error;
    EXPECT_FALSE(loader.load_entry((dir.path() / "config/tasks.yaml").string(), make_registry(), &config, &error));
    EXPECT_NE(error.find("unknown payload 'missing'"), std::string::npos) << error;
}