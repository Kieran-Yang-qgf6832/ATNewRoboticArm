/**
 * @file task_manager.hpp
 * @brief 任务层唯一编排者：Task 注册、加载、校验、调度与失败收尾
 *
 * 任务定义写在 @c tasks/<arm_type>/<task>.yaml，每臂型入口为
 * @c config/tasks.yaml（六轴）或 @c config/tasks_4dof.yaml（四轴）。
 *
 * 一个 **Task** 由若干 **Step** 组成，步骤通过 @ref TaskContext 驱动 arm_controller
 * 切换控制模式并下发指令。新增任务 = 新增一个 YAML 文件，不需要重新编译。
 *
 * @note 本类运行在普通 ROS 节点线程，允许阻塞式服务调用与内存分配，
 *       不受 arm_controller 实时控制路径的约束。
 *
 * @see TaskContext
 * @see step_types.hpp
 */

#pragma once

#include <functional>
#include <map>
#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <rclcpp/parameter_client.hpp>

#include <robot_msgs/tool_axis.hpp>

#include "task_manager/payload_types.hpp"
#include "task_manager/task_config.hpp"
#include "task_manager/step_registry.hpp"
#include "task_manager/step_types.hpp"
#include "context/task_context.hpp"

/**
 * @brief 任务层唯一编排者
 *
 * 生命周期：构造 → @ref load_config → 多次 @ref run_task。
 * 配置在 @ref load_config 中一次性解析并**全部校验**，任何非法配置都会在
 * 机械臂运动之前被拒绝。
 */
class CartesianReference;
class BoxMotion;
class BoxTargetResolver;
class BoxTargetStore;
class CartMotion;
class DetectionModeClient;
class JointConsoleMotion;
class JointMotion;
class PositionMotion;
class PregraspPlanner;
class RosIkClient;
class RosTaskClock;
class StateWaiter;

class TaskConfigLoader;
class TimedStateMotion;
class ToolCommandPublisher;
class IConsoleInputFactory;

class TaskManager {
public:
    /**
     * @brief 构造函数
     * @param node runner 节点，用于日志与参数
     * @param ctx  任务上下文，持有与 arm_controller 的全部窄接口引用
     * @param status_sink 任务状态出口；pos_move 的姿态漂移告警经它上报
     * @param console_input_factory joint_console 输入源工厂；nullptr 时 joint_console 步骤不可用
     * @note 不持有 @p ctx 的所有权，其生命周期必须覆盖本对象
     */
    TaskManager(const rclcpp::Node::SharedPtr& node, TaskContext* ctx,
                 std::function<void(const std::string&)> status_sink = {},
                 IConsoleInputFactory* console_input_factory = nullptr);

    /// 析构：Qt UI 窗口必须先于节点销毁
    ~TaskManager();

    /// @return 本次任务是否用过 Qt UI（进程退出时需要绕过 Qt/atexit 清理）
    bool used_ui() const { return used_ui_; }

    /**
     * @brief 加载并校验任务配置
     *
     * 读取入口文件（tasks_config）与每臂型全局默认，再扫描 task_dir 下的每个任务文件；
     * 对每个任务的每个步骤做语义校验（目标点存在、关节数匹配、字段白名单、安全上限等）。
     * 任一任务不合法即整体失败，保证不会出现「执行到一半才发现配置错误」。
     *
     * @param path  任务入口文件路径（config/tasks.yaml 或 config/tasks_4dof.yaml）
     * @param error 输出：失败原因
     * @return true 加载并校验成功
     */
    bool load_config(const std::string& path, std::string* error);

    /// @return 配置中全部任务名，用于错误提示
    std::vector<std::string> task_names() const;

    /**
     * @brief 执行一个任务
     *
     * 失败时切回 @c idel 并返回 false，**不抛出异常、不结束进程**，
     * 调用方可以继续下发新的任务。
     *
     * @param name 任务名
     * @return true 任务全部步骤正常完成
     */
    bool run_task(const std::string& name);

private:
    /// 按当前 TaskConfig 组装运动组件与步骤注册表
    bool build_components(std::string* error);

    /// 执行单个步骤
    bool run_step(const Step& step, std::string* error);

    enum class StepListOutcome { kCompleted, kStopped, kFailed };

    /**
     * @brief 顺序执行一组步骤，并在每个步骤后检查循环退出标志
     *
     * @param task_name 日志与错误定位用任务名
     * @param steps     待执行步骤（任务主体或恢复步骤）
     * @param until_flag 共享黑板中的退出标志键；为空表示不检查
     * @param error     输出：失败原因
     */
    StepListOutcome run_step_list(const std::string& task_name, const std::vector<Step>& steps,
                                  const std::string& until_flag, std::string* error);


    /// 失败收尾：请求控制器切回 idel
    void fall_back_to_idel();

    /// 把 step 的负载写入控制器（set_parameters 单参数原子更新）
    bool apply_payload_to_controller(const PayloadSpec& payload, std::string* error);

    /// 把控制器负载清零（空数组 = 无负载）
    bool clear_payload_in_controller(std::string* error);

    /// 任务结束/异常路径：清空任务上下文与控制器负载，失败只告警
    void clear_payload_best_effort();

    rclcpp::Node::SharedPtr node_; ///< runner 节点
    TaskContext* ctx_{nullptr};    ///< 任务上下文（不持有所有权）
    IConsoleInputFactory* console_input_factory_{nullptr}; ///< joint_console 输入源工厂

    std::function<void(const std::string&)> status_sink_;  ///< 任务状态出口（可为空）
    double step_timeout_{30.0};     ///< 单步骤超时（秒）
    double idel_hold_{0.3};         ///< 切到 idel 后的稳定时长（秒）
    double settle_duration_{0.3};   ///< 切入运动状态后的稳定时长（秒）
    /// box_move 是否约束工具轴：true 时按臂型 tool_axis 对齐到目标面 +Z
    /// （任意六种轴）；false 时只控位置。只有能控姿态的映射
    /// （full_6dof / tool_axis_5d）允许 true，xyz_q4 / xz_axis2d 由 profile 校验拒绝。
    bool box_move_tool_axis_{true};
    /// 工具轴：末端连杆坐标系下与末端工具朝向重合的轴，由臂型配置注入。
    /// 供 pos_move 的 orientation 验收与 box_move 的面轴使用，须与控制器映射一致。
    robot_msgs::tool_axis::ToolAxis tool_axis_{robot_msgs::tool_axis::ToolAxis::PlusZ};

    /// joint_console 缺省执行时间（秒），仅在步骤未写 duration 时使用
    double console_default_duration_{3.0};

    /**
     * @brief 切换状态后的稳定期（秒）
     *
     * 控制器把**实际**状态发布到 @c current_state 参数是由 500 ms wall timer 驱动的，
     * 因此 @c set_exp_state 之后立刻读该参数会读到切换前的旧值：例如请求 reset 时仍读到
     * @c idel，@ref wait_for_idel 会立刻返回假成功，步骤被跳过。
     *
     * 本值必须**大于控制器的状态刷新周期**（当前 500 ms）。若控制器侧的
     * @c state_timer_ 周期调整，这里必须同步调整，可通过 @c state_settle 参数覆盖。
     */
    double state_settle_{0.6};

    bool used_ui_{false}; ///< 本次运行是否创建过 Qt UI

    TaskConfig config_;                ///< 当前臂型的全局配置与全部任务
    std::string tool_cmd_topic_{"tool_cmd"}; ///< /tool_cmd 话题名
    std::string solve_ik_service_{"/arm_controller/solve_ik"}; ///< 控制器 IK 服务名
    double debug_axis_tolerance_deg_{0.0}; ///< 诊断放宽：覆盖 axis_tolerance（>0 时生效）
    double debug_box_tolerance_{0.0};      ///< 诊断放宽：覆盖 box_move 默认 tolerance（>0 时生效）
    std::unique_ptr<TaskConfigLoader> loader_; ///< 配置加载器
    std::unique_ptr<RosTaskClock> clock_;      ///< 任务层时钟
    std::unique_ptr<StateWaiter> state_waiter_;
    std::unique_ptr<CartesianReference> cartesian_reference_;
    std::unique_ptr<JointMotion> joint_motion_;
    std::unique_ptr<CartMotion> cart_motion_;
    std::unique_ptr<PositionMotion> position_motion_;
    std::unique_ptr<BoxTargetStore> box_target_store_;
    std::unique_ptr<BoxMotion> box_motion_;
    std::unique_ptr<BoxTargetResolver> pregrasp_target_resolver_;
    std::unique_ptr<RosIkClient> ik_client_;
    std::unique_ptr<PregraspPlanner> pregrasp_planner_;
    std::unique_ptr<TimedStateMotion> timed_state_motion_;
    std::unique_ptr<ToolCommandPublisher> tool_publisher_;
    std::unique_ptr<DetectionModeClient> detection_mode_client_;
    std::unique_ptr<rclcpp::SyncParametersClient> payload_client_; ///< /arm_controller 参数客户端

    std::unique_ptr<JointConsoleMotion> joint_console_motion_;
    /// 注册表放在最后：handler 持有组件引用，必须比组件先析构
    StepRegistry registry_;
};
