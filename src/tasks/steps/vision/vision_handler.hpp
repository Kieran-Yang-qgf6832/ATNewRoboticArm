/**
 * @file vision_handler.hpp
 * @brief vision 步骤：切换检测模式并等待目标连续多帧有效
 *
 * action=start|switch：调用 detector 的 set_detection_mode 服务，然后等待对应
 * 目标帧连续 3 帧 valid（默认超时 5 s）；action=stop：切 idle 并清空任务侧缓存。
 */

#pragma once

#include <string>

#include <rclcpp/logger.hpp>

#include "context/step_interfaces.hpp"
#include "modules/box_target.hpp"
#include "steps/common/clock.hpp"
#include "task_manager/step_handler.hpp"

class VisionHandler : public StepHandler {
public:
    VisionHandler(ITargetFaceProvider& targets, ITaskClock& clock, IDetectionModeClient& mode_client,
                  BoxTargetStore& target_store, rclcpp::Logger logger, std::string ground_frame,
                  std::string big_top_frame, std::string big_frame);

    const StepDescriptor& descriptor() const override;

    bool validate(Step* step, std::string* error) const override;

    StepResult run(const Step& step) override;

private:
    std::string target_frame_for_mode(const std::string& mode) const;

    bool wait_for_consecutive_targets(const std::string& frame, double timeout_s, int required_frames,
                                      std::string* error);

    ITargetFaceProvider& targets_;
    ITaskClock& clock_;
    IDetectionModeClient& mode_client_;
    BoxTargetStore& target_store_;
    rclcpp::Logger logger_;
    std::string ground_frame_;
    std::string big_top_frame_;
    std::string big_frame_;
};