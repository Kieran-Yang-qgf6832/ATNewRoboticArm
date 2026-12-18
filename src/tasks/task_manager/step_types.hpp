/**
 * @file step_types.hpp
 * @brief 任务步骤的语法定义与 YAML 解析
 *
 * 任务层是配置驱动的：一个 Task 由若干 Step 组成。步骤类型的静态属性由
 * 各 handler 的 descriptor() 自描述，本文件只负责 Step 数据结构与通用语法解析。
 *
 * @see TaskManager
 * @see StepHandler
 */

#pragma once

#include <map>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "task_manager/payload_types.hpp"

/**
 * @brief place_back / stack_pick 的单层抓放配置：上方关节点 + 可选抓取点
 */
struct PlacePose {
    std::vector<double> above;   ///< 上方关节点
    double descend{-1.0};        ///< place_back：垂直下降距离（米）；-1 表示未配置
    std::vector<double> grasp;   ///< stack_pick：抓取关节点
    std::vector<double> transfer; ///< stack_pick：吸住后去往的搬运/预备关节点
    std::string payload;         ///< stack_pick：抓取后负载名（如 big / sky）
    double lift{0.0};            ///< stack_pick：吸住后抬升距离（米）
};

/**
 * @brief 单个步骤的解析结果（语法层）
 *
 * 命名目标点（to）在配置加载阶段解析为具体的 target / position 数值。
 */
struct Step {
    std::string type;                ///< 步骤类型名
    double duration{0.0};            ///< 运动/等待时长（秒）
    double tolerance{0.0};           ///< 到位容差；0 表示由执行器取默认值
    bool has_tolerance{false};       ///< 步骤是否显式给出 tolerance（区分 0 与“未写”）
    std::vector<double> target;      ///< joint_move：绝对关节角（由 to 解析或直接给出）
    /// joint_waypoints / cart_waypoints：多路点轨迹。
    /// 关节空间每点为关节数维；笛卡尔空间每点为 [x, y, z, qx, qy, qz, qw]。
    std::vector<std::vector<double>> waypoints;
    std::vector<double> offset;      ///< cart_move / admittance_move：相对末端位移；box_move：视觉驻点附加偏移（均 3 维，基座系）
    std::vector<double> position;    ///< pos_move：基座系绝对目标 [x, y, z]（由 to 解析或直接给出）
    std::vector<double> orientation; ///< pos_move / box_move：目标姿态四元数 [x, y, z, w]（基座系；只约束工具轴）
    std::string action;              ///< tool：语义名（如 suck / release）；vision：start / switch / stop
    std::string mode;                ///< vision：ground / big_top / all / idle
    double timeout{0.0};             ///< vision：等待目标连续有效的超时（秒）；0 = 默认 5 s
    bool has_timeout{false};         ///< 步骤是否显式给出 timeout（区分 0 与“未写”）
    std::string to;                  ///< joint_move 引用 points；pos_move 引用 positions
    std::string frame;               ///< box_move：视觉目标帧名（空 = 用全局默认）
    bool use_cached_snapshot{false}; ///< box_move：直接使用 box_pregrasp 缓存的快照（跳过 max_age 重读）
    double tool_offset{-1.0};        ///< box_move：工具尖端沿 +z 到 link6 原点的距离（米）
    bool has_tool_offset{false};     ///< 步骤是否显式给出 tool_offset（区分 0 与“未写”）
    bool ui{false};                  ///< joint_console：true = 打开 Qt 输入窗口
    double max_drift_deg{0.0};       ///< pos_move：姿态漂移告警阈值（度）；0 = 用配置默认值
    /// box_pregrasp：覆盖全局 pregrasp 段的搜索参数；0 = 用全局默认
    double pregrasp_distance{0.0};
    double pregrasp_search_radius{0.0};
    double pregrasp_search_step{0.0};
    /// place_back：块种类 -> 按层号索引的放置配置
    std::map<std::string, std::vector<PlacePose>> places;
    /// 本 step 的负载：内联映射或命名库引用（加载期解析为 payload）
    PayloadSpec payload;
    bool has_payload{false};         ///< 是否显式写了负载
    std::string payload_ref;         ///< payload 写成字符串时的命名库名称
    /// handover_select：块种类 -> 命名负载库名称
    std::map<std::string, std::string> payload_refs;
    /// handover_select：块种类 -> 解析后的负载
    std::map<std::string, PayloadSpec> payloads;
    int yaml_line{0};                ///< 在 YAML 中的行号（1 起），用于报错定位
};

/**
 * @brief 步骤类型的静态属性（由 handler 自描述）
 */
struct StepDescriptor {
    bool known{false};              ///< 是否已注册；仅 registry 查询结果会置 true
    std::string type;               ///< 步骤类型名
    bool requires_idel{false};      ///< 执行前是否要求控制器处于 idel
    bool needs_duration{false};     ///< 是否必须提供正的 duration
    const char* exp_state{nullptr}; ///< 对应的控制器状态名；nullptr 表示不切换状态
    double max_tolerance{0.0};      ///< tolerance 硬上限；0 表示该类型不使用 tolerance
    std::vector<std::string> allowed_fields; ///< 可出现在任务文件中的字段白名单（type 自动允许）
};

/**
 * @brief 从 YAML 节点解析一个步骤（仅语法层）
 *
 * 校验内容：必须是映射、必须含 @c type、类型必须已知、不得出现该类型白名单外的
 * 字段、@c needs_duration 的类型必须给出正的 @c duration、数值字段类型正确。
 *
 * @param node     YAML 节点（任务文件中的一个元素）
 * @param registry 步骤注册表，提供已知类型、属性与字段白名单
 * @param step     输出：解析结果
 * @param error    输出：失败原因
 * @return true 解析成功
 */
bool parse_step(const YAML::Node& node, const class StepRegistry& registry, Step* step, std::string* error);

/**
 * @brief 解析步骤默认配置文件（不做 needs_duration 检查）
 *
 * 默认文件只提供可省略的字段（如 tolerance），不应因为缺少 duration
 * 被拒绝；其余语法与字段白名单规则与 parse_step 相同。
 */
bool parse_step_defaults(const YAML::Node& node, const class StepRegistry& registry, Step* step,
                         std::string* error);
