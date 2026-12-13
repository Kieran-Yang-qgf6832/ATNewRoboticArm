/**
 * @file motion_verifier.hpp
 * @brief 运动验收原语
 *
 * 统一提供关节残差、位置残差、姿态夹角与工具轴误差的计算，供各 handler
 * 按自己的步骤语义组合判据；不直接决定某个步骤是否通过。
 */

#pragma once

#include <cstddef>
#include <vector>

class MotionVerifier {
public:
    /**
     * @brief 最大关节残差
     * @param target       目标关节角（弧度）
     * @param actual       实测关节角（弧度）
     * @param worst_index  输出：残差最大的关节下标；可为 nullptr
     * @return 最大绝对残差（弧度）；长度不一致时返回 +inf
     */
    static double max_joint_error(const std::vector<double>& target, const std::vector<double>& actual,
                                  std::size_t* worst_index = nullptr);

    /**
     * @brief 位置残差
     * @param target 目标 [x, y, z]
     * @param actual 实测 [x, y, z]
     * @return 欧氏距离（米）；长度不足时返回 +inf
     */
    static double position_error(const std::vector<double>& target, const std::vector<double>& actual);

    /**
     * @brief 单轴最大位置残差
     * @param target 目标 [x, y, z, ...]
     * @param actual 实测 [x, y, z, ...]
     * @return max(|dx|, |dy|, |dz|)（米）；长度不足时返回 +inf
     */
    static double max_axis_position_error(const std::vector<double>& target, const std::vector<double>& actual);

    /**
     * @brief 两个四元数之间的夹角
     * @param from [x, y, z, w]
     * @param to   [x, y, z, w]
     * @return 夹角（度）；输入非法时返回 +inf
     */
    static double quaternion_angle_deg(const std::vector<double>& from, const std::vector<double>& to);

    /**
     * @brief 工具轴方向误差
     * @param target_quaternion 目标姿态 [x, y, z, w]
     * @param actual_quaternion 实测姿态 [x, y, z, w]
     * @param tool_axis         工具轴（末端连杆坐标系）
     * @param error_deg         输出：夹角（度）
     * @return true 计算成功
     */
    static bool tool_axis_error_deg(const std::vector<double>& target_quaternion,
                                    const std::vector<double>& actual_quaternion, int tool_axis, double* error_deg);
};