/**
 * @file ik_benchmark.cpp
 * @brief 逆解器离线基准：用于扫描信赖域 / LM 参数
 *
 * 做法：在关节限位内采样若干位形，用正运动学算出目标位姿，再让逆解器从给定的
 * 初值去求解。统计成功率、平均迭代次数与最差残余误差。
 *
 * 之所以要离线基准：调参若走「改代码 -> colcon build -> 起 MuJoCo -> 跑任务」
 * 一轮要两三分钟，而这里一次扫描几百个用例只要毫秒级。
 *
 * 用法：
 * @code{.sh}
 * ros2 run arm_controller ik_benchmark <urdf> [用例数] [lambda0] [trust0] [trust_grow] [trust_shrink]
 * @endcode
 *
 * @note 该可执行文件只用于离线调参，不参与控制器运行。
 */

#include "default6dof_task.hpp"
#include "kinematic.hpp"
#include "model_from_urdf.hpp"

#include <algorithm>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <memory>
#include <random>
#include <string>
#include <vector>

#include <Eigen/Dense>

namespace {

/// 采样关节角时避开限位端点，避免生成边界上的病态用例。
constexpr double kSampleLowerFraction = 0.15;
constexpr double kSampleUpperFraction = 0.85;

/// 判定「求解成功」的残余误差阈值，比求解器自身的 tolerance 宽松，
/// 用于反映「实际可用」而非「数值上收敛」。
constexpr double kUsableErrorNorm = 1e-4;

struct Case {
    Eigen::VectorXd target;      ///< 目标位姿
    Eigen::VectorXd true_joints; ///< 生成该目标位姿的真实关节角
};

/// 在限位内均匀采样关节角
Eigen::VectorXd sample_joints(
    const Eigen::VectorXd& lower, const Eigen::VectorXd& upper, std::mt19937* engine) {
    std::uniform_real_distribution<double> unit(0.0, 1.0);
    Eigen::VectorXd q(lower.size());
    for (Eigen::Index i = 0; i < lower.size(); ++i) {
        const double lo = lower(i) + kSampleLowerFraction * (upper(i) - lower(i));
        const double hi = lower(i) + kSampleUpperFraction * (upper(i) - lower(i));
        q(i)            = lo + unit(*engine) * (hi - lo);
    }
    return q;
}

/// 打印一行扫描结果
void report(
    const std::string& tag, int total, int converged, int usable, long long iterations,
    double worst_error, double elapsed_ms) {
    printf(
        "%-46s cases=%4d  converged=%5.1f%%  usable=%5.1f%%  avg_iter=%6.1f  worst_err=%.3e  %6.1f ms\n", tag.c_str(),
        total, 100.0 * converged / total, 100.0 * usable / total, static_cast<double>(iterations) / total, worst_error,
        elapsed_ms);
}

}  // namespace

int main(int argc, char** argv) {
    if (argc < 2) {
        fprintf(
            stderr,
            "usage: ik_benchmark <urdf> [cases] [lambda0] [trust0] [trust_grow] [trust_shrink] [seed_mode]\n"
            "  seed_mode: 0 = 零位形起解, 1 = 真实位形附近起解, 2 = 目标加微小扰动\n");
        return 1;
    }

    const std::string urdf_path = argv[1];
    const int case_count        = argc > 2 ? std::atoi(argv[2]) : 300;

    IKSolver::Tuning& tuning = IKSolver::tuning();
    if (argc > 3) tuning.lambda_initial = std::atof(argv[3]);
    if (argc > 4) tuning.trust_initial  = std::atof(argv[4]);
    if (argc > 5) tuning.trust_grow     = std::atof(argv[5]);
    if (argc > 6) tuning.trust_shrink   = std::atof(argv[6]);
    const int seed_mode = argc > 7 ? std::atoi(argv[7]) : 1;

    std::shared_ptr<ModelBase> model;
    try {
        model = std::make_shared<ModelFromURDF>(urdf_path, "link6");
    } catch (const std::exception& error) {
        fprintf(stderr, "failed to load model: %s\n", error.what());
        return 1;
    }
    auto mapping = std::make_shared<Default6DofTaskSpaceMapping>();
    IKSolver solver(model, mapping);

    const Eigen::VectorXd& lower = model->lower_joint_limit();
    const Eigen::VectorXd& upper = model->upper_joint_limit();

    std::mt19937 engine(20261008u);
    std::vector<Case> cases;
    cases.reserve(static_cast<std::size_t>(case_count));
    for (int i = 0; i < case_count; ++i) {
        Case item;
        item.true_joints = sample_joints(lower, upper, &engine);
        Eigen::VectorXd pose(6);
        if (!solver.task_position(item.true_joints, &pose)) {
            continue;
        }
        item.target = pose;
        cases.push_back(std::move(item));
    }

    // 初值：零位形，或真实位形附近加扰动
    std::normal_distribution<double> perturb(0.0, 0.15);
    Eigen::VectorXd seed;
    if (seed_mode == 0) {
        seed = Eigen::VectorXd::Zero(lower.size());
    }

    // seed_mode 2：复现「目标由外部给出、与自身正解略有出入」的情形——例如任务层
    // 用 TF 读末端位姿时，与控制器自身正运动学存在小幅姿态偏差。
    // 做法：把目标在任务空间里做微小扰动，初值取真实关节角（不加噪声）。
    if (seed_mode == 2) {
        std::uniform_real_distribution<double> unit(-1.0, 1.0);
        for (Case& item : cases) {
            for (int k = 0; k < 3; ++k) {
                item.target(k) += 0.005 * unit(engine);
            }
            for (int k = 3; k < 6; ++k) {
                item.target(k) += 0.02 * unit(engine);
            }
        }
    }

    const auto start = std::chrono::steady_clock::now();
    int converged = 0;
    int usable    = 0;
    long long iterations = 0;
    double worst_error = 0.0;

    // 单次求解耗时：p50/p99/max 是周期预算的实际依据。平均值会被大量「热启动一两步收敛」
    // 的样本稀释，掩盖少数慢样本——而 500 Hz 控制周期只关心最慢的那几次。
    std::vector<double> case_us;
    case_us.reserve(cases.size());

    for (const Case& item : cases) {
        Eigen::VectorXd guess = (seed_mode == 0) ? seed : item.true_joints;
        if (seed_mode == 1) {
            for (Eigen::Index i = 0; i < guess.size(); ++i) {
                guess(i) += perturb(engine);
            }
        }

        const auto case_start = std::chrono::steady_clock::now();
        Eigen::VectorXd solution = guess;
        const bool ok            = solver.solve(item.target, solution) == IKSolver::SolveResult::Converged;
        const auto case_end      = std::chrono::steady_clock::now();
        case_us.push_back(std::chrono::duration<double, std::micro>(case_end - case_start).count());

        const double error_norm  = solver.last_error_norm();
        iterations += solver.last_iterations();
        worst_error = std::max(worst_error, error_norm);
        if (ok) {
            ++converged;
        }
        if (error_norm < kUsableErrorNorm) {
            ++usable;
        }
    }

    const auto finish = std::chrono::steady_clock::now();
    const double elapsed_ms =
        std::chrono::duration<double, std::milli>(finish - start).count();

    char tag[256];
    snprintf(
        tag, sizeof(tag), "lambda0=%.0e trust0=%.2f grow=%.2f shrink=%.2f seed=%s", tuning.lambda_initial,
        tuning.trust_initial, tuning.trust_grow, tuning.trust_shrink, seed_mode == 0 ? "zero" : "near");
    report(tag, static_cast<int>(cases.size()), converged, usable, iterations, worst_error, elapsed_ms);

    if (!case_us.empty()) {
        std::sort(case_us.begin(), case_us.end());
        const auto percentile = [&case_us](double fraction) {
            const std::size_t index = static_cast<std::size_t>(fraction * (case_us.size() - 1));
            return case_us[std::min(index, case_us.size() - 1)];
        };
        // 500 Hz 周期 2 ms；补偿开启时每拍除了 IK 还要跑一次逆动力学（内部多次 FK），
        // 因此单次 IK 占用超过半个周期就没有余量了。
        constexpr double kBudgetUs = 1000.0;
        const auto over_budget = static_cast<int>(
            std::count_if(case_us.begin(), case_us.end(), [](double us) { return us > kBudgetUs; }));
        printf(
            "per-case solve: p50=%.0f us  p90=%.0f us  p99=%.0f us  max=%.0f us  "
            "over_budget(>%.0f us, 半周期)=%d  [%s]\n",
            percentile(0.50), percentile(0.90), percentile(0.99), case_us.back(), kBudgetUs, over_budget,
            over_budget == 0 ? "PASS" : "FAIL");
    }
    return 0;
}
