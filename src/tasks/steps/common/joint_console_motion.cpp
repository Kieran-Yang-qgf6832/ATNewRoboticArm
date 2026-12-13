#include "steps/common/joint_console_motion.hpp"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstddef>
#include <deque>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include <rclcpp/logging.hpp>

#include "modules/verify/motion_verifier.hpp"

namespace {

std::string trim(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

std::string to_lower(std::string text) {
    for (char& ch : text) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return text;
}

bool parse_numbers(const std::string& text, std::vector<double>* values) {
    values->clear();
    std::istringstream stream(text);
    double value = 0.0;
    while (stream >> value) {
        values->push_back(value);
    }
    return !values->empty() && stream.eof();
}

struct JointDeviation {
    double residual{0.0};
    double commanded{0.0};
    double moved{0.0};
};

JointDeviation joint_deviation(const std::vector<double>& start, const std::vector<double>& target,
                               const std::vector<double>& settled) {
    JointDeviation result;
    result.residual = MotionVerifier::max_joint_error(target, settled);
    for (std::size_t i = 0; i < settled.size(); ++i) {
        result.commanded = std::max(result.commanded, std::abs(target[i] - start[i]));
        result.moved     = std::max(result.moved, std::abs(settled[i] - start[i]));
    }
    return result;
}

} // namespace

JointConsoleMotion::JointConsoleMotion(IControllerStateClient& state, IJointStateProvider& joints,
                                       ITrajectorySink& trajectory, StateWaiter& states, ITaskClock& clock,
                                       JointConsoleConfig config, rclcpp::Logger logger)
    : state_(state)
    , joints_(joints)
    , trajectory_(trajectory)
    , states_(states)
    , clock_(clock)
    , config_(std::move(config))
    , logger_(logger) {}

StepResult JointConsoleMotion::ensure_joint_traj() {
    if (state_.controller_state(2.0) == "joint_traj") {
        return StepResult::success();
    }
    const StepResult switched = states_.switch_and_wait("joint_traj");
    if (!switched.ok) {
        return switched;
    }
    clock_.sleep_with_spin(config_.settle_duration);
    return StepResult::success();
}

StepResult JointConsoleMotion::run(const Step& step, IConsoleInput& input) {
    const std::vector<std::string>& joint_names = config_.joint_names;
    const std::size_t joint_count               = joint_names.size();
    const double default_duration              = step.duration > 0.0 ? step.duration : config_.default_duration;

    const StepResult entered = ensure_joint_traj();
    if (!entered.ok) {
        return entered;
    }

    std::string begin_error;
    if (!input.begin(joints_.joint_positions(), &begin_error)) {
        return StepResult::failure("joint_console: Qt UI unavailable: " + begin_error);
    }
    struct InputGuard {
        IConsoleInput* input{nullptr};
        ~InputGuard() {
            if (input != nullptr) {
                input->end();
            }
        }
    } input_guard{&input};

    std::string table;
    for (std::size_t i = 0; i < joint_count; ++i) {
        if (i != 0) {
            table += ", ";
        }
        table += joint_names[i];
        if (std::isfinite(config_.joint_min[i]) && std::isfinite(config_.joint_max[i])) {
            table += "[" + format_number(config_.joint_min[i], 4) + ", " + format_number(config_.joint_max[i], 4)
                     + "]";
        }
    }
    if (input.is_ui()) {
        RCLCPP_INFO(logger_, "joint_console: Qt UI 已打开；输入目标后点 Execute，Stop 立即切 idel，Exit 结束步骤");
    } else {
        RCLCPP_INFO(
            logger_,
            "joint_console: 逐项输入 %zu 个关节角（弧度），再输入执行时间（秒，回车取默认 %.2f）；"
            "输入途中回车取消本组，exit 结束，运动中 stop 立即停止",
            joint_count, default_duration);
    }
    RCLCPP_INFO(logger_, "joint_console: 关节顺序与限位（弧度） %s", table.c_str());
    if (config_.max_step_rad > 0.0) {
        RCLCPP_INFO(logger_, "joint_console: 单步最大变化 %s rad",
                    format_number(config_.max_step_rad, 4).c_str());
    }

    std::deque<std::string> pending;

    const auto next_line = [&](std::string* line) {
        while (clock_.ros_ok()) {
            input.pump_events();
            input.set_current_positions(joints_.joint_positions());
            if (input.closed()) {
                return false;
            }
            if (!pending.empty()) {
                *line = pending.front();
                pending.pop_front();
                return true;
            }
            if (input.try_pop_line(line)) {
                return true;
            }
            if (input.eof()) {
                return false;
            }
            clock_.sleep_with_spin(0.02);
        }
        return false;
    };

    while (clock_.ros_ok()) {
        input.set_moving(false);
        if (input.is_ui()) {
            RCLCPP_INFO(logger_, "joint_console> Qt UI 等待目标（Execute 下发，Stop 停止，Exit 结束）");
        } else {
            RCLCPP_INFO(logger_, "joint_console> 开始输入：逐项敲 %zu 个关节角（弧度），再敲执行时间（秒）",
                        joint_count);
        }

        std::vector<double> target(joint_count, 0.0);
        bool cancelled = false;
        bool quit      = false;
        for (std::size_t i = 0; i < joint_count && !cancelled && !quit;) {
            RCLCPP_INFO(logger_, "  [%zu/%zu] %s 角度 (rad)，回车取消本组: ", i + 1, joint_count,
                        joint_names[i].c_str());
            std::string line;
            if (!next_line(&line)) {
                RCLCPP_INFO(logger_, "joint_console: 输入源已关闭，结束步骤");
                return StepResult::success();
            }

            const std::string command = to_lower(trim(line));
            if (command == "exit" || command == "quit") {
                quit = true;
                break;
            }
            if (command == "stop") {
                RCLCPP_INFO(logger_, "joint_console: 当前没有运动，无需停止");
                continue;
            }
            if (command.empty()) {
                RCLCPP_INFO(logger_, "joint_console: 已取消本组输入");
                cancelled = true;
                break;
            }

            std::vector<double> values;
            if (!parse_numbers(command, &values)) {
                RCLCPP_WARN(logger_, "joint_console: 无法解析 '%s'，这里只收一个数字", command.c_str());
                continue;
            }
            if (values.size() != 1) {
                RCLCPP_WARN(logger_, "joint_console: 一次只输入一个数，收到 %zu 个；请重输 %s", values.size(),
                            joint_names[i].c_str());
                continue;
            }
            if (!std::isfinite(values.front())) {
                RCLCPP_WARN(logger_, "joint_console: %s 的角度不是有限值", joint_names[i].c_str());
                continue;
            }

            const double radians = values.front();
            if (radians < config_.joint_min[i] || radians > config_.joint_max[i]) {
                RCLCPP_WARN(logger_, "joint_console: %s = %s rad 超出限位 [%s, %s] rad，请重输",
                            joint_names[i].c_str(), format_number(radians, 4).c_str(),
                            format_number(config_.joint_min[i], 4).c_str(),
                            format_number(config_.joint_max[i], 4).c_str());
                continue;
            }

            target[i] = radians;
            RCLCPP_INFO(logger_, "  %s = %s rad", joint_names[i].c_str(), format_number(radians, 4).c_str());
            ++i;
        }
        if (quit) {
            RCLCPP_INFO(logger_, "joint_console: 结束交互");
            return StepResult::success();
        }
        if (cancelled) {
            continue;
        }

        double duration  = default_duration;
        bool duration_ok = false;
        while (!duration_ok && clock_.ros_ok()) {
            RCLCPP_INFO(logger_, "  [%zu/%zu] 执行时间 (s)，回车取默认 %s: ", joint_count + 1, joint_count + 1,
                        format_number(default_duration, 2).c_str());
            std::string line;
            if (!next_line(&line)) {
                RCLCPP_INFO(logger_, "joint_console: 输入源已关闭，结束步骤");
                return StepResult::success();
            }

            const std::string command = to_lower(trim(line));
            if (command == "exit" || command == "quit") {
                RCLCPP_INFO(logger_, "joint_console: 结束交互");
                return StepResult::success();
            }
            if (command == "stop") {
                RCLCPP_INFO(logger_, "joint_console: 当前没有运动，无需停止");
                continue;
            }
            if (command.empty()) {
                RCLCPP_INFO(logger_, "joint_console: 执行时间用默认值 %s s", format_number(duration, 2).c_str());
                duration_ok = true;
                break;
            }

            std::vector<double> values;
            if (!parse_numbers(command, &values)) {
                RCLCPP_WARN(logger_, "joint_console: 无法解析 '%s'，这里只收一个数字", command.c_str());
                continue;
            }
            if (values.size() != 1) {
                RCLCPP_WARN(logger_, "joint_console: 一次只输入一个数，收到 %zu 个", values.size());
                continue;
            }
            if (!(values.front() > 0.0) || !std::isfinite(values.front())) {
                RCLCPP_WARN(logger_, "joint_console: 执行时间必须为正数，收到 %s",
                            format_number(values.front(), 3).c_str());
                continue;
            }
            duration    = values.front();
            duration_ok = true;
        }
        if (!duration_ok) {
            return StepResult::failure("interrupted while waiting for terminal input");
        }

        if (!joints_.have_joint_states() || joints_.joint_positions().size() != joint_count) {
            return StepResult::failure("no valid /joint_states before publishing the joint trajectory");
        }
        if (config_.max_step_rad > 0.0) {
            const std::vector<double>& before = joints_.joint_positions();
            bool too_far                      = false;
            for (std::size_t i = 0; i < joint_count; ++i) {
                const double delta = std::abs(target[i] - before[i]);
                if (delta > config_.max_step_rad) {
                    RCLCPP_WARN(logger_, "joint_console: %s 单步变化 %s rad，超过上限 %s rad；本次输入作废",
                                joint_names[i].c_str(), format_number(delta, 4).c_str(),
                                format_number(config_.max_step_rad, 4).c_str());
                    too_far = true;
                    break;
                }
            }
            if (too_far) {
                continue;
            }
        }

        std::string echo;
        for (std::size_t i = 0; i < joint_count; ++i) {
            echo += (i == 0 ? "" : ", ");
            echo += joint_names[i] + "=" + format_number(target[i], 4) + "rad";
        }
        RCLCPP_INFO(logger_, "joint_console: 目标 %s", echo.c_str());
        RCLCPP_INFO(logger_, "joint_console: 执行时间 %.2f s", duration);

        const StepResult ready = ensure_joint_traj();
        if (!ready.ok) {
            return ready;
        }
        if (!joints_.have_joint_states() || joints_.joint_positions().size() != joint_count) {
            return StepResult::failure("no valid /joint_states before publishing the joint trajectory");
        }
        const std::vector<double> start = joints_.joint_positions();

        const std::vector<std::vector<float>> points{to_float(start), to_float(target)};
        const std::vector<float> seconds{0.0f, static_cast<float>(duration)};
        if (!trajectory_.publish_joint_traj(points, seconds)) {
            return StepResult::failure("failed to publish the joint trajectory");
        }
        RCLCPP_INFO(logger_, "joint_console: 轨迹已下发，运动中可输入 stop");

        input.set_moving(true);
        input.set_status("轨迹已下发，运动中可点 Stop", false);

        bool stopped = false;
        const double deadline = clock_.monotonic_seconds() + duration;
        while (clock_.ros_ok() && clock_.monotonic_seconds() < deadline) {
            input.pump_events();
            input.set_current_positions(joints_.joint_positions());
            std::string queued;
            while (input.try_pop_line(&queued)) {
                if (to_lower(trim(queued)) == "stop") {
                    if (state_.set_exp_state("idel")) {
                        RCLCPP_WARN(logger_, "joint_console: 收到 stop，控制器将停在当前位姿并切回 idel");
                        clock_.sleep_with_spin(config_.state_settle);
                        states_.wait_for_idel("stop");
                    } else {
                        RCLCPP_ERROR(logger_, "joint_console: 收到 stop，但切换 idel 失败");
                    }
                    stopped = true;
                    break;
                }
                pending.push_back(queued);
            }
            if (stopped) {
                break;
            }
            clock_.sleep_with_spin(0.02);
        }
        input.set_moving(false);
        if (!clock_.ros_ok()) {
            return StepResult::failure("interrupted while moving");
        }
        if (stopped) {
            continue;
        }

        const std::string state = state_.controller_state(2.0);
        if (state != "joint_traj") {
            return StepResult::failure(
                "arm_controller left joint_traj (now '" + (state.empty() ? std::string("<unknown>") : state)
                + "'); see the controller log for the failing stage (inverse kinematics / inverse dynamics)");
        }

        if (joints_.have_joint_states() && joints_.joint_positions().size() == joint_count) {
            const JointDeviation deviation = joint_deviation(start, target, joints_.joint_positions());
            bool off_target = false;
            if (!motion_looks_executed(deviation.residual, deviation.commanded, deviation.moved, step.tolerance,
                                       &off_target)) {
                return StepResult::failure(
                    "joint trajectory appears to have been ignored: moved " + std::to_string(deviation.moved)
                    + " rad of the commanded " + std::to_string(deviation.commanded) + " rad");
            }
            if (off_target) {
                RCLCPP_WARN(logger_, "joint_console: 到位残差 %.4f rad（容差 %.4f rad）", deviation.residual,
                            step.tolerance);
            } else {
                RCLCPP_INFO(logger_, "joint_console: 到位，最大关节误差 %.4f rad", deviation.residual);
            }
        }
    }

    return StepResult::success();
}