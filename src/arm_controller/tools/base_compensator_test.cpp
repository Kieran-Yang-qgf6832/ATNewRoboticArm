/**
 * @file base_compensator_test.cpp
 * @brief BaseCompensator 的离线数值自检（不依赖 ROS、不跑仿真）
 *
 * 补偿公式里最容易错的是坐标系方向与三个二阶项（欧拉 α×r、向心 ω×(ω×r)、
 * 科氏 2ω×v）。这三项只要少一项，编译期毫无提示、仿真里也只是「效果差一点」，
 * 很难定位。这里用「解析 vs 数值微分」把它们逐项钉住：
 *
 * 1. 基座静止：补偿必须是恒等变换（防坐标系反了）；
 * 2. 世界固定目标 + 运动基座：forward(T_wb, pose_c) 必须恒等于 T_wb0·plan（防位姿公式错）；
 * 3. 同一场景下把补偿后的位姿做中心差分，与解析速度/角速度逐项比对（防速度漏项）；
 * 4. 把解析速度做中心差分，与解析加速度逐项比对（防二阶项漏项）。
 *
 * 用法：ros2 run 不需要，直接执行可执行文件即可（退出码非 0 表示有检查失败）。
 */

#include "base_compensator.hpp"

#include <cmath>
#include <cstdio>
#include <string>

#include <Eigen/Dense>
#include <Eigen/Geometry>

namespace {

using arm_controller::BaseCompensator;
using arm_controller::BaseMotionSample;

constexpr double kStep = 1e-6;  ///< 中心差分步长（s）

int g_failures = 0;

void expect_near(const std::string& what, double actual, double expected, double tolerance) {
    const double error = std::abs(actual - expected);
    const bool ok      = error <= tolerance;
    if (!ok) {
        ++g_failures;
    }
    std::printf(
        "  [%s] %-42s actual=%+.9f expected=%+.9f |err|=%.3e tol=%.1e\n", ok ? "PASS" : "FAIL", what.c_str(), actual,
        expected, error, tolerance);
}

void expect_matrix_near(const std::string& what, const Eigen::Matrix3d& actual, const Eigen::Matrix3d& expected,
                        double tolerance) {
    const double error = (actual - expected).cwiseAbs().maxCoeff();
    const bool ok      = error <= tolerance;
    if (!ok) {
        ++g_failures;
    }
    std::printf("  [%s] %-42s |maxerr|=%.3e tol=%.1e\n", ok ? "PASS" : "FAIL", what.c_str(), error, tolerance);
}

/// 平面基座运动：x/y 平移 + yaw 旋转，给出解析的位姿/速度/加速度
struct PlanarBaseMotion {
    double amplitude_x{0.10};
    double amplitude_y{0.05};
    double amplitude_yaw{0.15};
    double freq_x{0.8};
    double freq_y{1.3};
    double freq_yaw{0.6};

    double x(double t) const { return amplitude_x * std::sin(freq_x * t); }
    double y(double t) const { return amplitude_y * std::sin(freq_y * t); }
    double yaw(double t) const { return amplitude_yaw * std::sin(freq_yaw * t); }

    double vx(double t) const { return amplitude_x * freq_x * std::cos(freq_x * t); }
    double vy(double t) const { return amplitude_y * freq_y * std::cos(freq_y * t); }
    double wz(double t) const { return amplitude_yaw * freq_yaw * std::cos(freq_yaw * t); }

    double ax(double t) const { return -amplitude_x * freq_x * freq_x * std::sin(freq_x * t); }
    double ay(double t) const { return -amplitude_y * freq_y * freq_y * std::sin(freq_y * t); }
    double alz(double t) const { return -amplitude_yaw * freq_yaw * freq_yaw * std::sin(freq_yaw * t); }

    BaseMotionSample sample(double t) const {
        BaseMotionSample out;
        out.stamp_ns             = 0;
        out.position             = Eigen::Vector3d(x(t), y(t), 0.0);
        out.orientation          = Eigen::Quaterniond(Eigen::AngleAxisd(yaw(t), Eigen::Vector3d::UnitZ()));
        out.linear_velocity      = Eigen::Vector3d(vx(t), vy(t), 0.0);
        out.angular_velocity     = Eigen::Vector3d(0.0, 0.0, wz(t));
        out.linear_acceleration  = Eigen::Vector3d(ax(t), ay(t), 0.0);
        out.angular_acceleration = Eigen::Vector3d(0.0, 0.0, alz(t));
        out.motion_active        = true;
        return out;
    }

    Eigen::Isometry3d pose(double t) const {
        Eigen::Isometry3d out = Eigen::Isometry3d::Identity();
        out.translation()     = Eigen::Vector3d(x(t), y(t), 0.0);
        out.linear()          = Eigen::AngleAxisd(yaw(t), Eigen::Vector3d::UnitZ()).toRotationMatrix();
        return out;
    }
};

/**
 * @brief 规划目标：位置匀速+匀加速，姿态绕**固定轴**匀速旋转
 *
 * 姿态特意用「固定轴 + 恒定角速度」，这样 `vel.tail` 里的 ω 与旋转矩阵的导数严格
 * 一致：若把旋转向量写成 `rv0 + w·t`，它的导数并不等于角速度（差一个右雅可比
 * `J_r(rv)`），在 |rv| ≈ 0.15 rad 时会带来 1e-3 量级的假失配，掩盖真正的错误。
 */
struct PlannedMotion {
    Eigen::Vector3d p0{0.45, -0.12, 0.30};
    Eigen::Vector3d v0{0.05, 0.02, -0.03};
    Eigen::Vector3d a0{0.01, -0.02, 0.005};
    Eigen::Vector3d rv0{0.10, -0.08, 0.14};
    /// 姿态的恒定角速度（world 系）；零向量表示姿态固定
    Eigen::Vector3d w0{0.03, 0.02, -0.01};

    Eigen::Matrix3d rotation(double t) const {
        const Eigen::Matrix3d base = Eigen::AngleAxisd(rv0.norm(), rv0.normalized()).toRotationMatrix();
        const double rate          = w0.norm();
        if (rate < 1e-15) {
            return base;
        }
        // 左乘（空间旋转）：绕**锚点系**固定轴旋转，角速度严格等于 w0。
        // 右乘得到的是体坐标系角速度，与任务向量的空间语义不一致。
        return Eigen::AngleAxisd(rate * t, w0 / rate).toRotationMatrix() * base;
    }

    Eigen::VectorXd pose(double t) const {
        Eigen::VectorXd out(6);
        const Eigen::Vector3d p = p0 + v0 * t + 0.5 * a0 * t * t;
        const Eigen::AngleAxisd angle_axis(rotation(t));
        const Eigen::Vector3d rv = angle_axis.angle() * angle_axis.axis();
        out << p, rv;
        return out;
    }
    Eigen::VectorXd velocity(double t) const {
        Eigen::VectorXd out(6);
        out << (v0 + a0 * t), w0;
        return out;
    }
    Eigen::VectorXd acceleration(double) const {
        Eigen::VectorXd out(6);
        out << a0, Eigen::Vector3d::Zero();
        return out;
    }
};

/// 旋转矩阵的中心差分角速度：ω = vee( (R⁺ − R⁻)/(2h) · Rᵀ )
Eigen::Vector3d numeric_angular_velocity(const Eigen::Matrix3d& r_minus, const Eigen::Matrix3d& r_plus,
                                         const Eigen::Matrix3d& r_mid) {
    const Eigen::Matrix3d derivative = (r_plus - r_minus) / (2.0 * kStep);
    const Eigen::Matrix3d skew       = derivative * r_mid.transpose();
    return Eigen::Vector3d(skew(2, 1), skew(0, 2), skew(1, 0));
}

void check_static_base() {
    std::printf("\n[1] 基座静止：补偿必须是恒等变换\n");
    BaseCompensator compensator;
    BaseMotionSample base;  // 默认全零、单位姿态
    if (!compensator.set_anchor(base)) {
        std::printf("  [FAIL] set_anchor 失败\n");
        ++g_failures;
        return;
    }

    Eigen::VectorXd pose(6), vel(6), acc(6), out_pose(6), out_vel(6), out_acc(6);
    pose << 0.42, -0.11, 0.28, 0.12, -0.07, 0.09;
    vel << 0.03, -0.02, 0.01, 0.02, 0.01, -0.015;
    acc << 0.004, 0.003, -0.002, 0.001, 0.002, -0.001;

    if (!compensator.compensate(pose, vel, acc, base, &out_pose, &out_vel, &out_acc)) {
        std::printf("  [FAIL] compensate 返回 false\n");
        ++g_failures;
        return;
    }
    for (int i = 0; i < 6; ++i) {
        expect_near("pose[" + std::to_string(i) + "]", out_pose(i), pose(i), 1e-12);
    }
    for (int i = 0; i < 6; ++i) {
        expect_near("vel[" + std::to_string(i) + "]", out_vel(i), vel(i), 1e-12);
    }
    for (int i = 0; i < 6; ++i) {
        expect_near("acc[" + std::to_string(i) + "]", out_acc(i), acc(i), 1e-12);
    }
}

void check_moving_base(const PlannedMotion& plan, double t0, const char* label) {
    std::printf("\n%s\n", label);
    PlanarBaseMotion motion;

    BaseCompensator compensator;
    const BaseMotionSample anchor = motion.sample(t0);
    const Eigen::Isometry3d world_base_anchor = motion.pose(t0);
    if (!compensator.set_anchor(anchor)) {
        std::printf("  [FAIL] set_anchor 失败\n");
        ++g_failures;
        return;
    }

    Eigen::VectorXd pose_m(6), vel_m(6), acc_m(6);
    pose_m.setZero();
    vel_m.setZero();
    acc_m.setZero();

    // 中心点解析值
    if (!compensator.compensate(plan.pose(t0), plan.velocity(t0), plan.acceleration(t0), motion.sample(t0), &pose_m, &vel_m,
                               &acc_m)) {
        std::printf("  [FAIL] compensate 返回 false\n");
        ++g_failures;
        return;
    }

    // 前后各一步，用于数值微分
    Eigen::VectorXd pose_minus(6), pose_plus(6), vel_minus(6), vel_plus(6), dummy_a(6), dummy_b(6);
    pose_minus.setZero(6);
    pose_plus.setZero(6);
    vel_minus.setZero(6);
    vel_plus.setZero(6);
    dummy_a.setZero(6);
    dummy_b.setZero(6);
    if (!compensator.compensate(plan.pose(t0 - kStep), plan.velocity(t0 - kStep), plan.acceleration(t0 - kStep),
                               motion.sample(t0 - kStep), &pose_minus, &vel_minus, &dummy_a)
        || !compensator.compensate(plan.pose(t0 + kStep), plan.velocity(t0 + kStep), plan.acceleration(t0 + kStep),
                                  motion.sample(t0 + kStep), &pose_plus, &vel_plus, &dummy_b)) {
        std::printf("  [FAIL] compensate 邻域采样失败\n");
        ++g_failures;
        return;
    }

    // (1) 位姿不变式：T_wb(t) · pose_c(t) 必须等于 T_wb0 · plan(t)
    const Eigen::Isometry3d expected_world = world_base_anchor * arm_controller::task_pose_to_isometry(plan.pose(t0));
    const Eigen::Isometry3d actual_world = motion.pose(t0) * arm_controller::task_pose_to_isometry(pose_m);
    expect_matrix_near("world 位姿不变式 (linear)", actual_world.linear(), expected_world.linear(), 1e-12);
    const Eigen::Vector3d translation_error = actual_world.translation() - expected_world.translation();
    expect_near("world 位姿不变式 (x)", translation_error.x(), 0.0, 1e-12);
    expect_near("world 位姿不变式 (y)", translation_error.y(), 0.0, 1e-12);
    expect_near("world 位姿不变式 (z)", translation_error.z(), 0.0, 1e-12);

    // (2) 线速度：数值微分 vs 解析
    for (int i = 0; i < 3; ++i) {
        const double numeric = (pose_plus(i) - pose_minus(i)) / (2.0 * kStep);
        expect_near("v_c[" + std::to_string(i) + "] numeric", numeric, vel_m(i), 2e-6);
    }

    // (3) 角速度：R 的中心差分 vs 解析
    const Eigen::Matrix3d r_minus = arm_controller::task_pose_to_isometry(pose_minus).linear();
    const Eigen::Matrix3d r_plus  = arm_controller::task_pose_to_isometry(pose_plus).linear();
    const Eigen::Matrix3d r_mid   = arm_controller::task_pose_to_isometry(pose_m).linear();
    const Eigen::Vector3d omega_numeric = numeric_angular_velocity(r_minus, r_plus, r_mid);
    for (int i = 0; i < 3; ++i) {
        expect_near("w_c[" + std::to_string(i) + "] numeric", omega_numeric(i), vel_m(3 + i), 2e-6);
    }

    // (4) 线加速度：解析速度的中心差分 vs 解析加速度
    for (int i = 0; i < 3; ++i) {
        const double numeric = (vel_plus(i) - vel_minus(i)) / (2.0 * kStep);
        expect_near("a_c[" + std::to_string(i) + "] numeric", numeric, acc_m(i), 2e-5);
    }

    // (5) 角加速度：解析角速度的中心差分 vs 解析角加速度
    for (int i = 0; i < 3; ++i) {
        const double numeric = (vel_plus(3 + i) - vel_minus(3 + i)) / (2.0 * kStep);
        expect_near("alpha_c[" + std::to_string(i) + "] numeric", numeric, acc_m(3 + i), 2e-5);
    }
}

}  // namespace

int main() {
    std::printf("BaseCompensator 数值自检（步长 h = %.1e s）\n", kStep);

    check_static_base();

    // 世界固定目标：plan 的速度/加速度为 0，补偿后基座系里的速度应完全由基座运动解释
    PlannedMotion fixed;
    fixed.v0.setZero();
    fixed.a0.setZero();
    fixed.w0.setZero();
    check_moving_base(fixed, 0.7, "[2] 世界固定目标 + 运动基座（t0 = 0.7 s）");

    // 规划目标自身在动：检验速度/加速度叠加的正确性
    PlannedMotion moving;
    check_moving_base(moving, 1.1, "[3] 规划目标运动 + 运动基座（t0 = 1.1 s）");

    if (g_failures == 0) {
        std::printf("\n全部检查通过。\n");
        return 0;
    }
    std::printf("\n%d 项检查失败。\n", g_failures);
    return 1;
}
