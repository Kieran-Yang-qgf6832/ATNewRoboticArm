/**
 * @file payload_types.hpp
 * @brief 任务层负载描述与校验
 *
 * 负载按均匀长方体处理：mass + size[x,y,z] 决定质量与转动惯量，
 * offset 是 link6 原点到负载几何中心的向量（link6 系），yaw 是绕 link6 z 轴的安装偏航。
 */

#pragma once

#include <array>
#include <string>

#include <yaml-cpp/yaml.h>

struct PayloadSpec {
    std::string name;                 ///< 命名负载库中的名称；内联负载为空
    double mass{0.0};                 ///< 质量（kg）
    std::array<double, 3> size{0.0, 0.0, 0.0};   ///< 长方体尺寸 [x, y, z]（m）
    std::array<double, 3> offset{0.0, 0.0, 0.0}; ///< link6 原点到几何中心（m）
    double yaw{0.0};                  ///< 绕 link6 z 轴的安装偏航（rad）
    bool valid{false};                ///< false = 无负载
};

/// 解析并校验一个负载映射：mass 必填，size 必填，offset/yaw 可选。
bool parse_payload_yaml(const YAML::Node& node, const std::string& context, PayloadSpec* payload,
                        std::string* error);