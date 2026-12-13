#include "adapters/controller/ik_client.hpp"

#include <chrono>
#include <thread>
#include <utility>

namespace {

IkResponse failure(uint8_t code, std::string message) {
    IkResponse response;
    response.success    = false;
    response.error_code = code;
    response.message    = std::move(message);
    return response;
}

} // namespace

RosIkClient::RosIkClient(rclcpp::Node::SharedPtr node, std::string service_name, double service_wait_s,
                         double request_timeout_s)
    : node_(std::move(node))
    , service_name_(std::move(service_name))
    , service_wait_s_(service_wait_s)
    , request_timeout_s_(request_timeout_s) {
    if (node_) {
        client_ = node_->create_client<robot_msgs::srv::SolveIK>(service_name_);
    }
}

IkResponse RosIkClient::solve(const IkRequest& request) {
    using Request = robot_msgs::srv::SolveIK::Request;
    if (!node_ || !client_) {
        return failure(Request::NOT_AVAILABLE, "SolveIK client is not initialized");
    }
    if (!client_->wait_for_service(std::chrono::duration<double>(service_wait_s_))) {
        return failure(
            Request::NOT_AVAILABLE,
            "SolveIK service '" + service_name_ + "' is not available within "
                + std::to_string(service_wait_s_) + " s");
    }

    auto message      = std::make_shared<robot_msgs::srv::SolveIK::Request>();
    message->mode     = request.mode;
    message->pose     = request.pose;
    message->seed     = request.seed;
    auto future = client_->async_send_request(message);

    // 任务层本身是单线程自旋（run_sequence 期间没有别的 executor 在跑），这里直接
    // 用 spin_some + 短睡眠轮询 future。不要用 spin_until_future_complete(node)：
    // 它会临时把节点加入 executor，任务结束后 rclcpp::shutdown() 可能卡住。
    const auto deadline =
        std::chrono::steady_clock::now() + std::chrono::duration<double>(request_timeout_s_);
    while (future.wait_for(std::chrono::milliseconds(0)) != std::future_status::ready) {
        if (!rclcpp::ok()) {
            return failure(Request::NOT_AVAILABLE, "SolveIK request interrupted by shutdown");
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            return failure(
                Request::NOT_AVAILABLE,
                "SolveIK request to '" + service_name_ + "' timed out after "
                    + std::to_string(request_timeout_s_) + " s");
        }
        rclcpp::spin_some(node_);
        std::this_thread::sleep_for(std::chrono::milliseconds(2));
    }

    const auto response = future.get();
    IkResponse converted;
    converted.success    = response->success;
    converted.error_code = response->error_code;
    converted.joints     = response->joints;
    converted.message    = response->message;
    return converted;
}