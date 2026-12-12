/**
 * @file step_types.hpp
 * @brief 任务步骤的类型定义、静态属性表与语法解析
 *
 * 任务层是配置驱动的：一条「序列」由若干「步骤」组成，每个步骤对应控制器的一个能力。
 * 本文件定义步骤的词汇表与解析规则，**不涉及执行**（执行见 task_executor.hpp）。
 *
 * 关键设计：@c requires_idel 等约束是**步骤类型的属性**（见 @ref step_spec），
 * 而不是 runner 中的硬编码名单。控制器新增「只能 idel 进出」的状态时，只需在这里
 * 给对应类型打上标记，不会出现「任务层忘记同步」的静默失效。
 *
 * @see TaskExecutor
 * @see tasks/config/tasks.yaml
 */

#pragma once

#include <functional>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

/**
 * @brief 单个步骤的解析结果（语法层）
 *
 * 仅承载 YAML 中直接写出的字段；@c to 到绝对关节角的解析、关节数校验等语义处理
 * 由 @ref TaskExecutor 在配置加载阶段完成。
 */
struct Step {
    std::string type;                ///< 步骤类型名，必须属于 @ref known_step_types
    double duration{0.0};            ///< 运动/等待时长（秒）
    double tolerance{0.0};           ///< 到位容差；0 表示由执行器取默认值
    std::vector<double> target;      ///< joint_move：绝对关节角（由 to 解析或直接给出）
    /// joint_waypoints / cart_waypoints：多路点轨迹。
    /// 关节空间每点为关节数维；笛卡尔空间每点为 [x, y, z, qx, qy, qz, qw]。
    std::vector<std::vector<double>> waypoints;
    std::vector<double> offset;      ///< cart_move / admittance_move：相对末端位移；box_move：视觉驻点附加偏移（均 3 维，基座系）
    std::vector<double> position;    ///< pos_move：基座系绝对目标 [x, y, z]（由 to 解析或直接给出）
    std::vector<double> orientation; ///< pos_move：目标姿态四元数 [x, y, z, w]（基座系；只约束 link6 z 轴）
    std::string action;              ///< tool：语义名（如 suck / release）
    std::string to;                  ///< joint_move 引用 points；pos_move 引用 positions
    std::string frame;               ///< box_move：视觉目标帧名（空 = 用全局默认）
    double tool_offset{-1.0};        ///< box_move：工具尖端沿 +z 到 link6 原点的距离（米）
    bool has_tool_offset{false};     ///< 步骤是否显式给出 tool_offset（区分 0 与“未写”）
    bool ui{false};                  ///< joint_console：true = 打开 Qt 输入窗口
    double max_drift_deg{0.0};       ///< pos_move：姿态漂移告警阈值（度）；0 = 用配置默认值
    /// box_pregrasp：覆盖全局 pregrasp 段的搜索参数；0 = 用全局默认
    double pregrasp_distance{0.0};
    double pregrasp_search_radius{0.0};
    double pregrasp_search_step{0.0};
    int yaml_line{0};                ///< 在 YAML 中的行号（1 起），用于报错定位
};

/**
 * @brief 步骤类型的静态属性
 *
 * @see step_spec
 */
struct StepSpec {
    bool known{false};              ///< 是否为已知类型
    bool requires_idel{false};      ///< 执行前是否要求控制器处于 idel
    bool needs_duration{false};     ///< 是否必须提供正的 duration
    const char* exp_state{nullptr}; ///< 对应的控制器状态名；nullptr 表示不切换状态
};

/**
 * @brief 步骤类型的静态属性（由 handler 自描述）
 *
 * 与 StepSpec 字段一致，但由每个 StepHandler 声明、StepRegistry 聚合，
 * 是注册表模式的元数据载体。
 */
struct StepDescriptor {
    bool known{false};              ///< 是否已注册；仅 registry 查询结果会置 true
    std::string type;               ///< 步骤类型名
    bool requires_idel{false};      ///< 执行前是否要求控制器处于 idel
    bool needs_duration{false};     ///< 是否必须提供正的 duration
    const char* exp_state{nullptr}; ///< 对应的控制器状态名；nullptr 表示不切换状态
};

/**
 * @brief 查询步骤类型的静态属性
 * @param type 步骤类型名
 * @return 属性；类型未知时 @c known 为 false
 */
StepSpec step_spec(const std::string& type);

/// @return 全部已知步骤类型名，用于错误提示
std::vector<std::string> known_step_types();

/**
 * @brief 从 YAML 节点解析一个步骤（仅语法层）
 *
 * 校验内容：必须是映射、必须含 @c type、类型必须已知、不得出现未知字段、
 * @c needs_duration 的类型必须给出正的 @c duration、数值字段类型正确。
 *
 * @param node     YAML 节点（序列中的一个元素）
 * @param registry 步骤注册表，提供已知类型与 needs_duration 属性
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

/**
 * @brief 过渡期兼容入口：使用旧静态表解析（注册表接入完成后删除）
 * @deprecated 新代码应使用带 StepRegistry 的重载
 */
bool parse_step(const YAML::Node& node, Step* step, std::string* error);
