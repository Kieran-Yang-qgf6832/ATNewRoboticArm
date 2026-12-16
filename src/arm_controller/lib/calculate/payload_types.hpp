/**
 * @file payload_types.hpp
 * @brief 末端负载参数与实时快照
 *
 * 负载按均匀长方体处理：mass + size[x,y,z] 决定质量与转动惯量，
 * offset 是 link6 原点到负载几何中心的向量（link6 系），yaw 是绕 link6 z 轴的安装偏航。
 */

#pragma once

#include <mutex>

#include <Eigen/Dense>

struct PayloadParams {
    double mass{0.0};                       ///< 质量（kg）
    Eigen::Vector3d size{0.0, 0.0, 0.0};    ///< 长方体尺寸 [x, y, z]（m）
    Eigen::Vector3d offset{0.0, 0.0, 0.0};  ///< link6 原点到几何中心（m）
    double yaw{0.0};                        ///< 绕 link6 z 轴的安装偏航（rad）
    bool valid{false};                      ///< false = 无负载
};

/**
 * @brief 控制器内部的负载快照
 *
 * 写入方是参数服务线程（非实时），读取方是 500 Hz 控制线程。用 try_lock：
 * 实时线程拿不到锁时沿用上一拍结果（或跳过本拍负载项），绝不阻塞。
 */
class PayloadState {
public:
    void set(const PayloadParams& params, double gravity_scale) {
        std::lock_guard<std::mutex> lock(mutex_);
        params_        = params;
        gravity_scale_ = gravity_scale;
    }

    void set_gravity_scale(double gravity_scale) {
        std::lock_guard<std::mutex> lock(mutex_);
        gravity_scale_ = gravity_scale;
    }

    bool snapshot(PayloadParams* params, double* gravity_scale) const {
        if (params == nullptr || gravity_scale == nullptr) {
            return false;
        }
        std::unique_lock<std::mutex> lock(mutex_, std::try_to_lock);
        if (!lock.owns_lock()) {
            return false;
        }
        *params        = params_;
        *gravity_scale = gravity_scale_;
        return true;
    }

private:
    mutable std::mutex mutex_;
    PayloadParams params_;
    double gravity_scale_{1.0};
};