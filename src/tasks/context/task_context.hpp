/**
 * @file task_context.hpp
 * @brief Task 级共享状态与依赖注入容器
 *
 * TaskContext 只持有窄接口引用与值语义数据：
 * - Options：关节顺序、话题名、参考系等运行参数；
 * - TaskParams / TaskTargets：当前任务的名称与命名目标点解析结果；
 * - TaskBlackboard：失败原因、警告计数与跨步骤共享的类型化键值数据；
 * - 对 Adapter 窄接口的引用（构造注入）。
 *
 * 禁止在 TaskContext 中创建或保存任何 rclcpp 订阅/发布器/服务客户端/tf2 Buffer。
 */

#pragma once

#include <string>
#include <vector>

#include <robot_msgs/contracts.hpp>

#include "context/step_interfaces.hpp"
#include "context/task_blackboard.hpp"
#include "context/task_params.hpp"
#include "context/task_targets.hpp"


class TaskContext {
public:
    struct Options {
        std::string controller_node{robot_msgs::contracts::kControllerNodeName}; ///< 控制器节点名
        std::vector<std::string> joints{               ///< 关节顺序，需与臂型总配置一致
            "joint1", "joint2", "joint3", "joint4", "joint5"};
        std::string cart_traj_topic{robot_msgs::contracts::kArmCartTrajTopic};      ///< 笛卡尔轨迹话题
        std::string joint_traj_topic{robot_msgs::contracts::kArmJointTrajTopic};    ///< 关节轨迹话题
        std::string admittance_topic{"arm_admittance"};    ///< 导纳期望轨迹话题
        std::string base_frame{robot_msgs::contracts::kBaseFrame};               ///< 末端位姿参考系
        std::string world_frame{"world"};                  ///< world 参考系
        std::string ee_frame{"link6"};                     ///< 末端执行器坐标系
        std::string target_face_topic{robot_msgs::contracts::kTargetFaceTopic};      ///< 单目标链路
        std::string big_target_face_topic{robot_msgs::contracts::kTargetFaceBigTopic}; ///< 大地块目标面
        std::string big_target_top_face_topic{           ///< 大地块顶面（堆塔放置）
            robot_msgs::contracts::kTargetFaceBigTopTopic};
        std::string sky_target_face_topic{robot_msgs::contracts::kTargetFaceSkyTopic}; ///< 天空块目标面
        std::string ground_target_face_topic{robot_msgs::contracts::kTargetFaceGroundTopic}; ///< 绿色区域中心
        std::string stack_target_face_topic{robot_msgs::contracts::kTargetFaceStackTopic}; ///< 堆塔目标
        std::string detection_mode_service{robot_msgs::contracts::kDetectionModeService}; ///< 检测模式服务
        double controller_idle_timeout{0.5};               ///< 切入任务前等待 idel 的最长时间（秒）
    };

    TaskContext(Options options, IControllerStateClient& controller, IJointStateProvider& joints,
                ITrajectorySink& trajectory, IFrameProvider& frames, ITargetFaceProvider& targets);

    const Options& options() const { return options_; }

    IControllerStateClient& controller() { return controller_; }
    const IControllerStateClient& controller() const { return controller_; }
    IJointStateProvider& joints() { return joints_; }
    ITrajectorySink& trajectory() { return trajectory_; }
    IFrameProvider& frames() { return frames_; }
    ITargetFaceProvider& target_faces() { return target_faces_; }

    /// 每次 Task 开始时重置任务级状态
    void reset_for_task(const TaskParams& params, const TaskTargets& task_targets);

    const TaskParams& params() const { return params_; }

    const TaskTargets& task_targets() const { return task_targets_; }

    /// 记录任务链不可恢复错误
    void fail(const std::string& message);

    bool failed() const { return blackboard_.failed; }

    const std::string& failure_message() const { return blackboard_.failure_message; }

    /// 非致命告警计数
    void add_warning() { ++blackboard_.warning_count; }

    int warning_count() const { return blackboard_.warning_count; }

    /// 跨步骤共享数据：布尔标志
    void set_bool(const std::string& key, bool value) { blackboard_.bools[key] = value; }

    bool get_bool(const std::string& key, bool fallback = false) const {
        const auto it = blackboard_.bools.find(key);
        return it == blackboard_.bools.end() ? fallback : it->second;
    }

    /// 跨步骤共享数据：整数计数
    void set_int(const std::string& key, int value) { blackboard_.ints[key] = value; }

    int get_int(const std::string& key, int fallback = 0) const {
        const auto it = blackboard_.ints.find(key);
        return it == blackboard_.ints.end() ? fallback : it->second;
    }

    /// 跨步骤共享数据：字符串
    void set_string(const std::string& key, const std::string& value) { blackboard_.strings[key] = value; }

    bool get_string(const std::string& key, std::string* value) const {
        const auto it = blackboard_.strings.find(key);
        if (it == blackboard_.strings.end()) {
            return false;
        }
        if (value != nullptr) {
            *value = it->second;
        }
        return true;
    }

    /// 非阻塞处理一次回调
    void spin_some() { controller_.spin_some(); }

    /// 当前任务负载（tool.suck 后到 release 前保持有效）
    void set_payload(const PayloadSpec& payload) { blackboard_.payload = payload; }

    void clear_payload() { blackboard_.payload = PayloadSpec{}; }

    const PayloadSpec& payload() const { return blackboard_.payload; }

    bool has_payload() const { return blackboard_.payload.valid; }

    bool wait_for_controller(double timeout_sec) const { return controller_.wait_for_service(timeout_sec); }

    bool wait_for_joint_states(double timeout_sec) { return joints_.wait_for_joint_states(timeout_sec); }

    std::string controller_state(double timeout_sec) const { return controller_.controller_state(timeout_sec); }

    bool require_controller_idel(const std::string& task_name, double timeout_sec = -1.0) const {
        return controller_.require_controller_idel(task_name, timeout_sec);
    }

private:
    Options options_;
    IControllerStateClient& controller_;
    IJointStateProvider& joints_;
    ITrajectorySink& trajectory_;
    IFrameProvider& frames_;
    ITargetFaceProvider& target_faces_;
    TaskParams params_;
    TaskTargets task_targets_;
    TaskBlackboard blackboard_;
};
