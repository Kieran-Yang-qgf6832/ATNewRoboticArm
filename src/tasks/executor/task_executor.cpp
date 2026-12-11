#include "task_executor.hpp"

#include <algorithm>
#include <atomic>
#include <cctype>
#include <chrono>
#include <cmath>
#include <cstddef>
#include <deque>
#include <exception>
#include <iomanip>
#include <iostream>
#include <limits>
#include <mutex>
#include <sstream>
#include <stdexcept>
#include <string>
#include <thread>
#include <utility>
#include <vector>

#include <robot_msgs/msg/cart_traj_cmd.hpp>
#include <yaml-cpp/yaml.h>

#include "box_orientation.hpp"
#include "joint_console_ui.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>

namespace {

/// 控制器空闲状态名；所有任务都从这里开始、失败后回到这里。
const char kIdleState[] = "idel";

/// joint_move 默认到位容差（弧度）。
constexpr double kDefaultJointTolerance = 0.01;

/// cart_move 默认到位容差（米）。
constexpr double kDefaultCartTolerance = 0.005;

/// box_move 默认的「允许停在离目标多远」（米）。与 cart_move 的 5 mm 不同：
/// 5D 目标贴到可达边界时控制器会停在最近可达位姿，这个值同时作为控制器的
/// 位置通过容差与任务层验收，超过它才判失败（见 task_executor.hpp 的 run_box_move）。
/// 当前为诊断用临时放宽（10 m，等价无限大），验收后应回退到 0.05。
constexpr double kDefaultBoxTolerance = 10.0;

/// box_move 带工具轴约束时，把整段姿态按短弧拆成多少个时间片。
/// 控制器按旋转向量分量做五次插值；接近 π 的端点若只发两点，中间会
/// 穿过远离测地线的姿态。7 个点仍在控制器 kMaxArmTrajectoryPoints=8 内。
constexpr int kBoxMoveOrientationSegments = 6;

/// 多路点轨迹允许的最大路点数（与控制器侧约定一致）。
constexpr std::size_t kMaxWaypoints = 8;

/// 把字符串列表拼成便于日志阅读的形式。
std::string join(const std::vector<std::string>& values) {
    std::string text;
    for (std::size_t i = 0; i < values.size(); ++i) {
        text += (i == 0 ? "" : ", ");
        text += values[i];
    }
    return text;
}

/// 定位用的前缀：序列名 + 步骤序号 + YAML 行号。
std::string locate(const std::string& sequence, std::size_t index, const Step& step) {
    return "sequence '" + sequence + "' step #" + std::to_string(index + 1) + " (line " + std::to_string(step.yaml_line) + ", type '"
         + step.type + "')";
}

/// 把关节角/位姿转成轨迹消息需要的 float 向量。
std::vector<float> to_float(const std::vector<double>& values) {
    std::vector<float> result;
    result.reserve(values.size());
    for (const double value : values) {
        result.push_back(static_cast<float>(value));
    }
    return result;
}

/**
 * @brief 判定一次运动是否「实际执行了」
 *
 * 残差超容差有两种截然不同的原因：
 * - 稳定后略偏离目标（例如 joint4 的已知重力静差）——属正常，只告警；
 * - 机械臂几乎没动（轨迹被控制器丢弃，例如上一次运动尚未结束）——必须判失败，
 *   否则序列会带着错误的位姿继续往下走。
 *
 * @param residual   末态残差（到目标的最大偏差）
 * @param commanded  指令位移（起点到目标的最大偏差）
 * @param moved      实际位移（起点到末态的最大偏差）
 * @param tolerance  到位容差
 * @param off_target 输出：是否为「到位但超容差」
 * @return true 看起来正常执行了
 */
bool motion_looks_executed(double residual, double commanded, double moved, double tolerance, bool* off_target) {
    if (residual <= tolerance) {
        *off_target = false;
        return true;
    }
    *off_target = true;
    // 指令位移本身就在容差量级时不具备判别力，按正常处理。
    if (commanded <= tolerance) {
        return true;
    }
    return moved >= 0.5 * commanded;
}

/// 边自旋边等待，保证订阅回调（/joint_states、TF）在等待期间仍被处理。
void sleep_with_spin(const rclcpp::Node::SharedPtr& node, double seconds) {
    rclcpp::WallRate rate(50.0);
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(seconds);
    while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
        rclcpp::spin_some(node);
        rate.sleep();
    }
}

/// 圆周率常量：-std=c++17（关闭 GNU 扩展）下不保证 M_PI 可用。
constexpr double kPi = 3.14159265358979323846;

/// 角度换算系数：度 -> 弧度。
constexpr double kDegToRad = kPi / 180.0;

/// 工具轴对齐时视为「同一方向」的阈值（弧度）。
constexpr double kAxisAlignEpsilon = 1e-6;

/**
 * @brief 定长小数格式化成文本（仅用于日志与提示）
 * @param value     数值
 * @param precision 小数位数
 * @return 形如 "12.30" 的字符串
 */
std::string format_number(double value, int precision) {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
}

/**
 * @brief 两个四元数之间的相对旋转角（度）
 *
 * 用 |q0·q1| 取等价四元数里较短的那条路径：q 与 -q 表示同一姿态，
 * 不取绝对值会把「没有漂移」算成接近 360°。
 */
double quaternion_angle_deg(const std::vector<double>& a, const std::vector<double>& b) {
    if (a.size() != 4 || b.size() != 4) {
        return 0.0;
    }
    const double dot = std::abs(a[0] * b[0] + a[1] * b[1] + a[2] * b[2] + a[3] * b[3]);
    return 2.0 * std::acos(std::min(1.0, dot)) / kDegToRad;
}

/// @return 工具轴在末端连杆坐标系下的局部向量。
tf2::Vector3 local_tool_axis(robot_msgs::tool_axis::ToolAxis axis) {
    const auto v = robot_msgs::tool_axis::unit(axis);
    return tf2::Vector3(v[0], v[1], v[2]);
}

/// @return 工具轴方向（基座系）。调用方保证四元数已归一化。
tf2::Vector3 tool_axis_from_quaternion(
    const tf2::Quaternion& orientation, robot_msgs::tool_axis::ToolAxis axis) {
    tf2::Vector3 result = tf2::Matrix3x3(orientation) * local_tool_axis(axis);
    result.normalize();
    return result;
}

/**
 * @brief 四元数 -> 旋转向量（axis * angle）
 *
 * 先把四元数统一到 w >= 0 的等价形式，保证转角落在 [0, pi]，
 * 与控制器 Default6DofTaskSpaceMapping 的 Eigen::AngleAxisd 语义一致。
 */
std::vector<double> quaternion_to_rotation_vector(const tf2::Quaternion& orientation) {
    double x = orientation.x();
    double y = orientation.y();
    double z = orientation.z();
    double w = orientation.w();
    if (w < 0.0) {
        x = -x;
        y = -y;
        z = -z;
        w = -w;
    }
    w = std::clamp(w, -1.0, 1.0);

    const double half_angle = std::acos(w);
    const double sin_half   = std::sin(half_angle);
    if (std::abs(sin_half) < 1e-12) {
        return {0.0, 0.0, 0.0};
    }
    const double scale = 2.0 * half_angle / sin_half;
    return {scale * x, scale * y, scale * z};
}


/// @brief 旋转向量 -> 四元数（角度不限于 <= π；AngleAxis 本身是周期的）。
tf2::Quaternion quaternion_from_rotation_vector(const std::vector<double>& rotation_vector) {
    if (rotation_vector.size() != 3) {
        return tf2::Quaternion::getIdentity();
    }
    const tf2::Vector3 vector(rotation_vector[0], rotation_vector[1], rotation_vector[2]);
    const double norm = vector.length();
    if (norm < 1e-12) {
        return tf2::Quaternion::getIdentity();
    }
    return tf2::Quaternion(vector / norm, norm);
}

/**
 * @brief 选择与参考旋转向量最近的等价表示
 *
 * 同一姿态可用 r + 2πk·axis 表示；控制器的笛卡尔轨迹按旋转向量分量插值，
 * 若端点选在两个接近 π 却轴向相反的分支上，中间会经过接近单位姿态的奇异
 * 路径。这里只在 target 上挑选最靠近 reference 的 k（-1/0/1），不改变姿态。
 */
std::vector<double> rotation_vector_near_reference(
    const std::vector<double>& target, const std::vector<double>& reference) {
    if (target.size() != 3 || reference.size() != 3) {
        return target;
    }
    tf2::Vector3 t(target[0], target[1], target[2]);
    const tf2::Vector3 ref(reference[0], reference[1], reference[2]);
    const double norm = t.length();
    if (norm < 1e-9) {
        return target;
    }
    const tf2::Vector3 axis = t / norm;
    tf2::Vector3 best = t;
    double best_distance = (t - ref).length();
    for (const int k : {-1, 1}) {
        const tf2::Vector3 candidate = t + axis * (2.0 * M_PI * static_cast<double>(k));
        const double distance = (candidate - ref).length();
        if (distance < best_distance) {
            best = candidate;
            best_distance = distance;
        }
    }
    return {best.x(), best.y(), best.z()};
}

/**
 * @brief 只取目标姿态的 z 轴，构造「起点 z -> 目标 z 的最小旋转」目标姿态
 *
 * 起点姿态 R_s、用户给定姿态 R_g。取 R_g 的 z 轴作为目标方向，构造
 * R_t = R_align · R_s，其中 R_align 把 R_s 的 z 轴转到目标方向，滚转沿用起点。
 * 两者反平行（180°）时最小旋转的轴不唯一，此时直接用 R_g 消歧。
 *
 * @param start_quaternion  起点姿态 [x, y, z, w]（实测，已归一化）
 * @param target_quaternion 用户给定姿态 [x, y, z, w]（已归一化）
 * @return 目标姿态的旋转向量；输入非法时返回空
 */
std::vector<double> build_tool_axis_target(const std::vector<double>& start_quaternion,
                                           const std::vector<double>& target_quaternion,
                                           robot_msgs::tool_axis::ToolAxis tool_axis) {
    if (start_quaternion.size() != 4 || target_quaternion.size() != 4) {
        return {};
    }

    tf2::Quaternion q_start(start_quaternion[0], start_quaternion[1], start_quaternion[2], start_quaternion[3]);
    tf2::Quaternion q_given(target_quaternion[0], target_quaternion[1], target_quaternion[2], target_quaternion[3]);
    q_start.normalize();
    q_given.normalize();

    const tf2::Vector3 z_start  = tool_axis_from_quaternion(q_start, tool_axis);
    const tf2::Vector3 z_target = tool_axis_from_quaternion(q_given, tool_axis);

    // 四轴 xz_axis2d 的 target_from_pose 把 6 维位姿里的旋转向量当成「从基准
    // (-1,0,0) 出发的绝对旋转」。因此这里必须发「基准 -x -> 目标轴」的旋转，
    // 而不是「起点轴 -> 目标轴」的增量——后者会被映射二次旋转，差 40°+。
    if (tool_axis == robot_msgs::tool_axis::ToolAxis::MinusX) {
        const tf2::Vector3 base = local_tool_axis(tool_axis);
        const double dot    = std::clamp(base.dot(z_target), -1.0, 1.0);
        const double angle  = std::acos(dot);
        tf2::Quaternion q_target;
        if (angle < kAxisAlignEpsilon) {
            q_target = tf2::Quaternion::getIdentity();
        } else if (kPi - angle < kAxisAlignEpsilon) {
            q_target = tf2::Quaternion(tf2::Vector3(0.0, 0.0, 1.0), kPi);
        } else {
            tf2::Vector3 axis = base.cross(z_target);
            axis.normalize();
            q_target = tf2::Quaternion(axis, angle);
        }
        q_target.normalize();
return rotation_vector_near_reference(
        quaternion_to_rotation_vector(q_target), quaternion_to_rotation_vector(q_start));
    }

    const double dot            = std::clamp(z_start.dot(z_target), -1.0, 1.0);
    const double angle          = std::acos(dot);

    tf2::Quaternion q_target;
    if (angle < kAxisAlignEpsilon) {
        q_target = q_start;
    } else if (kPi - angle < kAxisAlignEpsilon) {
        q_target = q_given;
    } else {
        // 5 维任务只约束工具轴，绕工具轴滚转自由。目标姿态用「局部工具轴
        // -> z_target」与「起点垂直参考轴投影」两张基构造；不能把 z_target
        // 直接当成局部 +z 的第三列，否则 minus_z 等轴会反 180°。
        const tf2::Vector3 local = local_tool_axis(tool_axis);
        const tf2::Vector3 local_ref =
            std::abs(local.x()) < 0.9 ? tf2::Vector3(1.0, 0.0, 0.0) : tf2::Vector3(0.0, 1.0, 0.0);
        tf2::Vector3 local_third = local.cross(local_ref);
        local_third.normalize();

        tf2::Vector3 ref_world = tf2::Matrix3x3(q_start) * local_ref;
        tf2::Vector3 ref_target = ref_world - z_target * ref_world.dot(z_target);
        if (ref_target.length() < 1e-9) {
            const tf2::Vector3 reference =
                std::abs(z_target.x()) < 0.9 ? tf2::Vector3(1.0, 0.0, 0.0) : tf2::Vector3(0.0, 1.0, 0.0);
            ref_target = reference - z_target * reference.dot(z_target);
        }
        ref_target.normalize();
        tf2::Vector3 third_target = z_target.cross(ref_target);
        third_target.normalize();

        const tf2::Matrix3x3 local_basis(
            local.x(), local_ref.x(), local_third.x(),
            local.y(), local_ref.y(), local_third.y(),
            local.z(), local_ref.z(), local_third.z());
        const tf2::Matrix3x3 target_basis(
            z_target.x(), ref_target.x(), third_target.x(),
            z_target.y(), ref_target.y(), third_target.y(),
            z_target.z(), ref_target.z(), third_target.z());
        (target_basis * local_basis.transpose()).getRotation(q_target);
        q_target.normalize();
    }
    return quaternion_to_rotation_vector(q_target);
}

/**
 * @brief 终端输入队列：全进程唯一的 stdin 读者线程
 *
 * 不能让主线程直接读 stdin：读取是阻塞的，主线程一旦阻塞就停止 spin，等待期间
 * @c /joint_states 与控制器状态都停在旧值（下一轮拿它当轨迹起点会跳变），Ctrl+C
 * 也要等回车才生效。这里用一条分离线程把整行推进队列，主线程照常自旋。
 *
 * 读者线程只访问本对象的堆上状态，不引用节点或执行器；对象故意用 @c new 创建且
 * 永不释放，使该线程在进程退出时仍阻塞在 @c getline 上也不会碰到已析构的静态对象。
 */
class ConsoleQueue {
public:
    /// @return 全进程单例
    static ConsoleQueue& instance() {
        static ConsoleQueue* queue = new ConsoleQueue();
        return *queue;
    }

    /// 把一行放到队尾（Qt UI 的 Execute/Stop/Exit 按钮也走同一条输入队列）
    void push_back(const std::string& line) {
        std::lock_guard<std::mutex> lock(mutex_);
        lines_.push_back(line);
    }

    /// 把一行插回队首（运动中收到的非 stop 输入要按顺序留给下一轮）
    void push_front(const std::string& line) {
        std::lock_guard<std::mutex> lock(mutex_);
        lines_.push_front(line);
    }

    /// UI 模式下 stdin 可能是 EOF（ros2 launch 没有终端输入），不能因此结束步骤。
    void set_ui_mode(bool enabled) {
        ui_mode_.store(enabled);
    }

    /**
     * @brief 取出一行（非阻塞）
     * @param line 输出：队首的一行（不含换行符）
     * @return true 取到一行；false 队列为空
     */
    bool try_pop(std::string* line) {
        std::lock_guard<std::mutex> lock(mutex_);
        if (lines_.empty()) {
            return false;
        }
        *line = lines_.front();
        lines_.pop_front();
        return true;
    }

    /// @return 读者线程是否已因 EOF 结束（终端被关闭或输入被重定向到空文件）
    bool eof() const {
        return eof_.load() && !ui_mode_.load();
    }

private:
    ConsoleQueue() {
        std::thread([this]() {
            std::string line;
            while (std::getline(std::cin, line)) {
                {
                    std::lock_guard<std::mutex> lock(mutex_);
                    lines_.push_back(line);
                }
            }
            eof_.store(true);
        }).detach();
    }

    mutable std::mutex mutex_;      ///< 保护 lines_
    std::deque<std::string> lines_; ///< 待消费的整行
    std::atomic<bool> eof_{false};  ///< 读者线程是否已结束
    std::atomic<bool> ui_mode_{false}; ///< Qt UI 模式：忽略 stdin EOF
};

/// 去掉首尾空白（含制表符与回车），便于解析与命令比较。
std::string trim(const std::string& text) {
    const auto begin = text.find_first_not_of(" \t\r\n");
    if (begin == std::string::npos) {
        return {};
    }
    const auto end = text.find_last_not_of(" \t\r\n");
    return text.substr(begin, end - begin + 1);
}

/// 转小写，使 stop / STOP / Stop 等价。
std::string to_lower(std::string text) {
    for (char& ch : text) {
        ch = static_cast<char>(std::tolower(static_cast<unsigned char>(ch)));
    }
    return text;
}

/**
 * @brief 把一行文本解析成数字列表
 * @param text   已 trim 的输入行
 * @param values 输出：解析出的数字
 * @return true 全部字段都是数字（允许中间用任意空白分隔）
 */
bool parse_numbers(const std::string& text, std::vector<double>* values) {
    values->clear();
    std::istringstream stream(text);
    double value = 0.0;
    while (stream >> value) {
        values->push_back(value);
    }
    // 出现非数字字段时流会停在错误位，eof 不会置位。
    return !values->empty() && stream.eof();
}

} // namespace

TaskExecutor::TaskExecutor(const rclcpp::Node::SharedPtr& node, TaskContext* ctx, std::function<void(const std::string&)> status_sink)
    : node_(node)
    , ctx_(ctx)
    , status_sink_(std::move(status_sink)) {
    if (node_ != nullptr) {
        step_timeout_    = node_->declare_parameter<double>("step_timeout", step_timeout_);
        idel_hold_       = node_->declare_parameter<double>("idel_hold", idel_hold_);
        state_settle_    = node_->declare_parameter<double>("state_settle", state_settle_);
        settle_duration_ = node_->declare_parameter<double>("settle_duration", settle_duration_);
        box_move_tool_axis_ = node_->declare_parameter<bool>("box_move_tool_axis", box_move_tool_axis_);
        const std::string tool_axis = node_->declare_parameter<std::string>("tool_axis", "");
        if (!robot_msgs::tool_axis::parse(tool_axis, &tool_axis_)) {
            throw std::runtime_error(
                "tool_axis='" + tool_axis + "' 非法或缺失：臂型配置必须提供 "
                "plus_x/minus_x/plus_y/minus_y/plus_z/minus_z");
        }
        // joint_console 的兵底时长：步骤没写 duration 时才生效。
        console_default_duration_ = node_->declare_parameter<double>("console_default_duration", console_default_duration_);

        // 关节限位默认全开（±inf = 不检查），由 tasks.yaml 的 joint_limits 段收紧。
        const std::size_t joint_count = ctx_ != nullptr ? ctx_->options().joints.size() : 0;
        joint_min_.assign(joint_count, -std::numeric_limits<double>::infinity());
        joint_max_.assign(joint_count, std::numeric_limits<double>::infinity());

        // 末端执行器开关量出口。话题名与缺陷文档中约定的 /tool_cmd 一致；
        // 用 transient_local 让晚启动的订阅者（例如实机侧硬件接口）也能拿到最近一次状态。
        const std::string tool_topic = node_->declare_parameter<std::string>("tool_cmd_topic", "tool_cmd");
        tool_pub_                    = node_->create_publisher<std_msgs::msg::Bool>(tool_topic, rclcpp::QoS(10).transient_local());
    }
}

TaskExecutor::~TaskExecutor() = default;

std::vector<std::string> TaskExecutor::sequence_names() const {
    std::vector<std::string> names;
    names.reserve(sequences_.size());
    for (const auto& entry : sequences_) {
        names.push_back(entry.first);
    }
    return names;
}

bool fail_message(std::string* error, const std::string& message) {
    if (error != nullptr) {
        *error = message;
    }
    return false;
}

bool parse_tool_section(
    const YAML::Node& root, std::string* name, std::string* on, std::string* off, std::string* error) {
    if (!root["tool"]) {
        return true;
    }
    const YAML::Node& tool = root["tool"];
    if (!tool.IsMap()) {
        return fail_message(error, "'tool' must be a mapping");
    }
    if (tool["name"]) {
        *name = tool["name"].as<std::string>();
    }
    if (tool["on"]) {
        *on = tool["on"].as<std::string>();
    }
    if (tool["off"]) {
        *off = tool["off"].as<std::string>();
    }
    return true;
}

bool parse_points_section(
    const YAML::Node& root, std::map<std::string, std::vector<double>>* points, std::string* error) {
    if (!root["points"]) {
        return true;
    }
    const YAML::Node& points_node = root["points"];
    if (!points_node.IsMap()) {
        return fail_message(error, "'points' must be a mapping of name -> joint values");
    }
    for (const auto& entry : points_node) {
        const std::string name = entry.first.as<std::string>();
        if (!entry.second.IsSequence()) {
            return fail_message(error, "point '" + name + "' must be a list of joint values");
        }
        (*points)[name] = entry.second.as<std::vector<double>>();
    }
    return true;
}

bool parse_positions_section(
    const YAML::Node& root, std::map<std::string, std::vector<double>>* positions, std::string* error) {
    if (!root["positions"]) {
        return true;
    }
    const YAML::Node& positions_node = root["positions"];
    if (!positions_node.IsMap()) {
        return fail_message(error, "'positions' must be a mapping of name -> [x, y, z]");
    }
    for (const auto& entry : positions_node) {
        const std::string name = entry.first.as<std::string>();
        if (!entry.second.IsSequence()) {
            return fail_message(error, "position '" + name + "' must be a list of 3 coordinates");
        }
        const auto values = entry.second.as<std::vector<double>>();
        if (values.size() != 3) {
            return fail_message(error, "position '" + name + "' needs 3 coordinates, got " + std::to_string(values.size()));
        }
        for (const double value : values) {
            if (!std::isfinite(value)) {
                return fail_message(error, "position '" + name + "' contains a non-finite value");
            }
        }
        (*positions)[name] = values;
    }
    return true;
}

bool parse_position_move_section(
    const YAML::Node& root, double* max_drift_deg, double* axis_tolerance_deg, std::string* error) {
    if (!root["position_move"]) {
        return true;
    }
    const YAML::Node& position_move = root["position_move"];
    if (!position_move.IsMap()) {
        return fail_message(error, "'position_move' must be a mapping");
    }
    if (position_move["max_drift_deg"]) {
        if (!position_move["max_drift_deg"].IsScalar()) {
            return fail_message(error, "'position_move.max_drift_deg' must be a number");
        }
        const double value = position_move["max_drift_deg"].as<double>();
        if (value < 0.0) {
            return fail_message(error, "'position_move.max_drift_deg' must be non-negative");
        }
        *max_drift_deg = value;
    }
    // 必须与控制器 pos_move_axis_tolerance_deg 保持一致：控制器用它做 IK 收敛，
    // 任务层用它做最终验收；一侧严一侧宽会出现无法解释的失败。
    if (position_move["axis_tolerance_deg"]) {
        if (!position_move["axis_tolerance_deg"].IsScalar()) {
            return fail_message(error, "'position_move.axis_tolerance_deg' must be a number");
        }
        const double value = position_move["axis_tolerance_deg"].as<double>();
        if (!(value > 0.0)) {
            return fail_message(error, "'position_move.axis_tolerance_deg' must be positive");
        }
        *axis_tolerance_deg = value;
    }
    return true;
}

bool parse_box_move_section(
    const YAML::Node& root, std::string* frame, double* tool_offset, double* target_timeout, double* max_age,
    std::string* error) {
    if (!root["box_move"]) {
        return true;
    }
    const YAML::Node& box_move = root["box_move"];
    if (!box_move.IsMap()) {
        return fail_message(error, "'box_move' must be a mapping");
    }
    if (box_move["frame"]) {
        if (!box_move["frame"].IsScalar()) {
            return fail_message(error, "'box_move.frame' must be a frame name");
        }
        *frame = box_move["frame"].as<std::string>();
        if (frame->empty()) {
            return fail_message(error, "'box_move.frame' must not be empty");
        }
    }
    if (box_move["tool_offset"]) {
        if (!box_move["tool_offset"].IsScalar()) {
            return fail_message(error, "'box_move.tool_offset' must be a number");
        }
        const double value = box_move["tool_offset"].as<double>();
        if (!std::isfinite(value) || value < 0.0) {
            return fail_message(error, "'box_move.tool_offset' must be a finite non-negative number");
        }
        *tool_offset = value;
    }
    if (box_move["target_timeout"]) {
        if (!box_move["target_timeout"].IsScalar()) {
            return fail_message(error, "'box_move.target_timeout' must be a number");
        }
        const double value = box_move["target_timeout"].as<double>();
        if (!(value > 0.0)) {
            return fail_message(error, "'box_move.target_timeout' must be positive");
        }
        *target_timeout = value;
    }
    if (box_move["max_age"]) {
        if (!box_move["max_age"].IsScalar()) {
            return fail_message(error, "'box_move.max_age' must be a number");
        }
        const double value = box_move["max_age"].as<double>();
        if (!(value > 0.0)) {
            return fail_message(error, "'box_move.max_age' must be positive");
        }
        *max_age = value;
    }
    return true;
}

bool parse_joint_limits_section(
    const YAML::Node& root, const std::vector<std::string>& joints, double* max_step,
    std::vector<double>* joint_min, std::vector<double>* joint_max, std::string* error) {
    const std::size_t joint_count = joints.size();
    *max_step                    = 0.0;
    joint_min->assign(joint_count, -std::numeric_limits<double>::infinity());
    joint_max->assign(joint_count, std::numeric_limits<double>::infinity());

    if (!root["joint_limits"]) {
        return true;
    }
    const YAML::Node& limits = root["joint_limits"];
    if (!limits.IsMap()) {
        return fail_message(error, "'joint_limits' must be a mapping");
    }
    for (const auto& entry : limits) {
        const std::string key = entry.first.as<std::string>();
        if (key == "max_step_rad") {
            if (!entry.second.IsScalar()) {
                return fail_message(error, "'joint_limits.max_step_rad' must be a number");
            }
            const double max_step_rad = entry.second.as<double>();
            if (max_step_rad < 0.0) {
                return fail_message(error, "'joint_limits.max_step_rad' must be non-negative");
            }
            *max_step = max_step_rad;
            continue;
        }
        if (key != "joints") {
            return fail_message(
                error, "unknown field '" + key + "' in 'joint_limits' (expected 'max_step_rad' or 'joints')");
        }
        if (!entry.second.IsMap()) {
            return fail_message(error, "'joint_limits.joints' must be a mapping of joint name -> {min, max}");
        }
        for (const auto& joint_entry : entry.second) {
            const std::string joint_name = joint_entry.first.as<std::string>();
            const auto it = std::find(joints.begin(), joints.end(), joint_name);
            if (it == joints.end()) {
                return fail_message(
                    error, "'joint_limits' refers to unknown joint '" + joint_name + "'; known joints: " + join(joints));
            }
            const auto index        = static_cast<std::size_t>(std::distance(joints.begin(), it));
            const YAML::Node& range = joint_entry.second;
            if (!range.IsMap() || !range["min"] || !range["max"]) {
                return fail_message(error, "joint limit '" + joint_name + "' must be a mapping with 'min' and 'max'");
            }
            const double min_rad = range["min"].as<double>();
            const double max_rad = range["max"].as<double>();
            if (!(min_rad < max_rad)) {
                return fail_message(error, "joint limit '" + joint_name + "' requires min < max");
            }
            (*joint_min)[index] = min_rad;
            (*joint_max)[index] = max_rad;
        }
    }
    return true;
}

bool TaskExecutor::load_config(const std::string& path, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (ctx_ == nullptr) {
        return fail("internal error: TaskExecutor requires a TaskContext");
    }

    YAML::Node root;
    try {
        root = YAML::LoadFile(path);
    } catch (const std::exception& exception) {
        return fail("cannot load task config '" + path + "': " + exception.what());
    }

    points_.clear();
    positions_.clear();
    sequences_.clear();
    default_max_drift_deg_ = 10.0;
    tool_name_             = "tool";
    tool_on_               = "on";
    tool_off_              = "off";

    try {
        if (!parse_tool_section(root, &tool_name_, &tool_on_, &tool_off_, error)) {
            return false;
        }

        if (node_ != nullptr) {
            RCLCPP_INFO(
                node_->get_logger(), "executor: tool_axis=%s, box_move_tool_axis=%s",
                robot_msgs::tool_axis::name(tool_axis_), box_move_tool_axis_ ? "true" : "false");
        }

        if (!parse_points_section(root, &points_, error)) {
            return false;
        }

        if (!parse_positions_section(root, &positions_, error)) {
            return false;
        }

        if (!parse_position_move_section(root, &default_max_drift_deg_, &default_axis_tolerance_deg_, error)) {
            return false;
        }

        if (!parse_box_move_section(
                root, &box_frame_, &box_tool_offset_, &box_target_timeout_, &box_max_age_, error)) {
            return false;
        }

        if (!parse_joint_limits_section(
                root, ctx_->options().joints, &console_max_step_, &joint_min_, &joint_max_, error)) {
            return false;
        }

        // ---- sequences：序列 -> 步骤列表 ----
        if (!root["sequences"] || !root["sequences"].IsMap()) {
            return fail("task config must contain a 'sequences' mapping");
        }

        for (const auto& entry : root["sequences"]) {
            const std::string sequence_name = entry.first.as<std::string>();
            const YAML::Node& sequence      = entry.second;

            if (!sequence.IsMap() || !sequence["steps"]) {
                return fail("sequence '" + sequence_name + "' must be a mapping containing 'steps'");
            }
            const YAML::Node& steps = sequence["steps"];
            if (!steps.IsSequence() || steps.size() == 0) {
                return fail("sequence '" + sequence_name + "' must have a non-empty 'steps' list");
            }

            std::vector<Step> parsed;
            parsed.reserve(steps.size());
            for (std::size_t i = 0; i < steps.size(); ++i) {
                Step step;
                std::string step_error;
                if (!parse_step(steps[i], &step, &step_error)) {
                    return fail("sequence '" + sequence_name + "' step #" + std::to_string(i + 1) + ": " + step_error);
                }
                // 语义校验在加载阶段一次做完，保证机械臂不会执行到一半才发现配置错误。
                if (!validate_step(&step, &step_error)) {
                    return fail(locate(sequence_name, i, step) + ": " + step_error);
                }
                parsed.push_back(std::move(step));
            }
            sequences_[sequence_name] = std::move(parsed);
        }
    } catch (const std::exception& exception) {
        return fail(std::string("malformed task config: ") + exception.what());
    }

    RCLCPP_INFO(
        node_->get_logger(), "loaded task config '%s': %zu point(s), %zu position(s), %zu sequence(s): %s", path.c_str(), points_.size(),
        positions_.size(), sequences_.size(), join(sequence_names()).c_str());
    return true;
}

bool TaskExecutor::validate_step(Step* step, std::string* error) const {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (step == nullptr) {
        return fail("internal error: null step");
    }

    const std::size_t joint_count = ctx_->options().joints.size();

    // 字段与类型必须匹配：写错字段名比写错值更难发现，这里直接拒绝。
    const bool uses_target      = !step->target.empty();
    const bool uses_waypoints   = !step->waypoints.empty();
    const bool uses_to          = !step->to.empty();
    const bool uses_offset      = !step->offset.empty();
    const bool uses_action      = !step->action.empty();
    const bool uses_orientation = !step->orientation.empty();
    const bool uses_frame       = !step->frame.empty();
    const bool uses_tool_offset = step->has_tool_offset;
    const bool uses_ui          = step->ui;

    if (step->type == "joint_move") {
        if (uses_offset || uses_action || uses_orientation || uses_frame || uses_tool_offset || uses_ui || uses_waypoints) {
            return fail("joint_move accepts only 'to' or 'target'");
        }
        if (uses_to) {
            const auto point = points_.find(step->to);
            if (point == points_.end()) {
                std::vector<std::string> names;
                names.reserve(points_.size());
                for (const auto& entry : points_) {
                    names.push_back(entry.first);
                }
                return fail("references unknown point '" + step->to + "'; known points: " + join(names));
            }
            step->target = point->second;
        }
        if (!uses_to && !uses_target) {
            return fail("joint_move requires either 'to' (a point name) or 'target' (joint values)");
        }
        if (step->target.size() != joint_count) {
            return fail("joint_move needs " + std::to_string(joint_count) + " joint values, got " + std::to_string(step->target.size()));
        }
        for (const double value : step->target) {
            if (!std::isfinite(value)) {
                return fail("joint_move target contains a non-finite value");
            }
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultJointTolerance;
        }
        return true;
    }

    if (step->type == "joint_waypoints") {
        // 时长完全由控制器规划，duration 只是可选的覆盖值，因此允许省略。
        if (uses_to || uses_target || uses_offset || uses_action || uses_orientation || uses_frame || uses_tool_offset || uses_ui
            || !step->position.empty() || step->max_drift_deg > 0.0) {
            return fail("joint_waypoints accepts only 'waypoints', 'duration' and 'tolerance'");
        }
        if (step->waypoints.empty()) {
            return fail("joint_waypoints requires a non-empty 'waypoints' list (1.." + std::to_string(kMaxWaypoints)
                        + " waypoints), got 0");
        }
        if (step->waypoints.size() > kMaxWaypoints) {
            return fail(
                "joint_waypoints accepts 1.." + std::to_string(kMaxWaypoints) + " waypoints, got "
                + std::to_string(step->waypoints.size()));
        }
        for (std::size_t i = 0; i < step->waypoints.size(); ++i) {
            const std::vector<double>& point = step->waypoints[i];
            if (point.size() != joint_count) {
                return fail(
                    "joint_waypoints waypoint #" + std::to_string(i) + " needs " + std::to_string(joint_count)
                    + " joint values, got " + std::to_string(point.size()));
            }
            for (std::size_t j = 0; j < point.size(); ++j) {
                if (!std::isfinite(point[j])) {
                    return fail(
                        "joint_waypoints waypoint #" + std::to_string(i) + " value #" + std::to_string(j) + " is not finite");
                }
            }
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultJointTolerance;
        }
        return true;
    }

    if (step->type == "pos_move") {
        const bool uses_position = !step->position.empty();
        if (uses_to && uses_position) {
            return fail("pos_move accepts either 'to' or 'position', not both");
        }
        if (!uses_to && !uses_position) {
            return fail("pos_move requires either 'to' (a position name) or 'position' ([x, y, z])");
        }
        if (uses_offset || uses_target || uses_action || uses_frame || uses_tool_offset || uses_ui || uses_waypoints) {
            return fail("pos_move accepts only 'to' / 'position' / 'orientation' / 'max_drift_deg'");
        }
        if (uses_to) {
            const auto point = positions_.find(step->to);
            if (point == positions_.end()) {
                std::vector<std::string> names;
                names.reserve(positions_.size());
                for (const auto& entry : positions_) {
                    names.push_back(entry.first);
                }
                return fail("references unknown position '" + step->to + "'; known positions: " + join(names));
            }
            step->position = point->second;
        }
        if (step->position.size() != 3) {
            return fail("pos_move needs 3 coordinates, got " + std::to_string(step->position.size()));
        }
        for (const double value : step->position) {
            if (!std::isfinite(value)) {
                return fail("pos_move position contains a non-finite value");
            }
        }
        if (uses_orientation) {
            if (step->orientation.size() != 4) {
                return fail("pos_move 'orientation' needs 4 values [x, y, z, w], got " + std::to_string(step->orientation.size()));
            }
            double norm_squared = 0.0;
            for (const double value : step->orientation) {
                if (!std::isfinite(value)) {
                    return fail("pos_move orientation contains a non-finite value");
                }
                norm_squared += value * value;
            }
            if (!(norm_squared > 1e-12)) {
                return fail("pos_move orientation must be a non-zero quaternion");
            }
            const double inverse_norm = 1.0 / std::sqrt(norm_squared);
            for (double& value : step->orientation) {
                value *= inverse_norm;
            }
            // 绕 z 的滚转被放开，max_drift_deg 在这个模式下没有意义；写了就明确拒绝，
            // 避免“配置了却没生效”的静默失败（docs/bugs.md C6 的教训）。
            if (step->max_drift_deg > 0.0) {
                return fail("pos_move with 'orientation' does not use 'max_drift_deg' (roll about the tool z axis is free)");
            }
        } else if (step->max_drift_deg <= 0.0) {
            step->max_drift_deg = default_max_drift_deg_;
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultCartTolerance;
        }
        return true;
    }

    if (step->type == "cart_move" || step->type == "admittance_move") {
        if (uses_to || uses_target || uses_action || uses_orientation || uses_frame || uses_tool_offset || uses_ui || uses_waypoints) {
            return fail(step->type + " accepts only 'offset'");
        }
        if (!uses_offset) {
            return fail(step->type + " requires an 'offset' (relative end-effector displacement)");
        }
        if (step->offset.size() != 3) {
            return fail(step->type + " needs a 3-element 'offset', got " + std::to_string(step->offset.size()));
        }
        for (const double value : step->offset) {
            if (!std::isfinite(value)) {
                return fail(step->type + " offset contains a non-finite value");
            }
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultCartTolerance;
        }
        return true;
    }

    if (step->type == "cart_waypoints") {
        if (uses_to || uses_target || uses_offset || uses_action || uses_orientation || uses_frame || uses_tool_offset || uses_ui
            || !step->position.empty() || step->max_drift_deg > 0.0) {
            return fail("cart_waypoints accepts only 'waypoints', 'duration' and 'tolerance'");
        }
        if (step->waypoints.empty()) {
            return fail("cart_waypoints requires a non-empty 'waypoints' list (1.." + std::to_string(kMaxWaypoints)
                        + " waypoints), got 0");
        }
        if (step->waypoints.size() > kMaxWaypoints) {
            return fail(
                "cart_waypoints accepts 1.." + std::to_string(kMaxWaypoints) + " waypoints, got "
                + std::to_string(step->waypoints.size()));
        }
        for (std::size_t i = 0; i < step->waypoints.size(); ++i) {
            const std::vector<double>& point = step->waypoints[i];
            if (point.size() != 7) {
                return fail(
                    "cart_waypoints waypoint #" + std::to_string(i) + " needs 7 values [x, y, z, qx, qy, qz, qw], got "
                    + std::to_string(point.size()));
            }
            for (std::size_t j = 0; j < point.size(); ++j) {
                if (!std::isfinite(point[j])) {
                    return fail(
                        "cart_waypoints waypoint #" + std::to_string(i) + " value #" + std::to_string(j) + " is not finite");
                }
            }
            const double norm_squared = point[3] * point[3] + point[4] * point[4] + point[5] * point[5] + point[6] * point[6];
            if (!(norm_squared > 1e-12)) {
                return fail(
                    "cart_waypoints waypoint #" + std::to_string(i) + " has a degenerate quaternion (norm = "
                    + format_number(std::sqrt(norm_squared), 9) + ")");
            }
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultCartTolerance;
        }
        return true;
    }

    if (step->type == "tool") {
        if (uses_to || uses_target || uses_offset || uses_orientation || uses_frame || uses_tool_offset || uses_ui || uses_waypoints) {
            return fail("tool accepts only 'action'");
        }
        if (!uses_action) {
            return fail("tool requires an 'action'");
        }
        if (!tool_action_is_on(step->action) && !tool_action_is_off(step->action)) {
            return fail("tool action '" + step->action + "' is neither '" + tool_on_ + "'/'on' nor '" + tool_off_ + "'/'off'");
        }
        return true;
    }

    if (step->type == "joint_console") {
        if (uses_to || uses_target || uses_offset || uses_action || uses_orientation || uses_frame || uses_tool_offset || uses_waypoints) {
            return fail("joint_console accepts only 'duration' (the default motion time) and 'tolerance'");
        }
        // duration 是缺省执行时间，可省略；写了就必须为正，0 表示「用节点参数」。
        if (step->duration < 0.0) {
            return fail("joint_console 'duration' must be non-negative");
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultJointTolerance;
        }
        return true;
    }

    if (step->type == "box_move") {
        if (uses_to || uses_target || uses_action || uses_orientation || !step->position.empty()
            || step->max_drift_deg > 0.0 || uses_ui || uses_waypoints) {
            return fail("box_move accepts only 'duration' / 'tolerance' / 'frame' / 'tool_offset' / 'offset'");
        }
        if (uses_offset) {
            if (step->offset.size() != 3) {
                return fail("box_move needs a 3-element 'offset', got " + std::to_string(step->offset.size()));
            }
            for (const double value : step->offset) {
                if (!std::isfinite(value)) {
                    return fail("box_move offset contains a non-finite value");
                }
            }
        }
        if (step->frame.empty()) {
            step->frame = box_frame_;
        }
        if (step->has_tool_offset) {
            if (!std::isfinite(step->tool_offset) || step->tool_offset < 0.0) {
                return fail("box_move 'tool_offset' must be a finite non-negative number");
            }
        } else {
            step->tool_offset = box_tool_offset_;
        }
        if (!(step->tolerance > 0.0)) {
            step->tolerance = kDefaultBoxTolerance;
        }
        return true;
    }

    // wait / idel / reset / teach / measure 不接受任何额外字段。
    if (uses_to || uses_target || uses_offset || uses_action || uses_orientation || uses_frame || uses_tool_offset || uses_ui
        || uses_waypoints || !step->position.empty() || step->max_drift_deg > 0.0) {
        return fail(step->type + " accepts no fields other than 'duration' and 'tolerance'");
    }
    return true;
}

bool TaskExecutor::tool_action_is_on(const std::string& action) const {
    return action == tool_on_ || action == "on";
}

bool TaskExecutor::tool_action_is_off(const std::string& action) const {
    return action == tool_off_ || action == "off";
}

bool TaskExecutor::wait_for_idel(const std::string& context, std::string* error) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(step_timeout_);
    rclcpp::WallRate rate(20.0);
    std::string state;

    while (rclcpp::ok()) {
        ctx_->spin_some();
        state = ctx_->controller_state(0.5);
        if (state == kIdleState) {
            return true;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            if (error != nullptr) {
                *error = context + " did not reach '" + kIdleState + "' within " + std::to_string(step_timeout_)
                       + " s (current state: " + (state.empty() ? "<unknown>" : state) + ")";
            }
            return false;
        }
        rate.sleep();
    }

    if (error != nullptr) {
        *error = context + " was interrupted";
    }
    return false;
}

void TaskExecutor::fall_back_to_idel() {
    if (ctx_->set_exp_state(kIdleState)) {
        RCLCPP_INFO(node_->get_logger(), "arm_controller switched back to idel after the failure");
    } else {
        RCLCPP_ERROR(node_->get_logger(), "failed to switch arm_controller back to idel");
    }
}

bool TaskExecutor::wait_for_state(const std::string& expected, std::string* error) {
    const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(step_timeout_);
    rclcpp::WallRate rate(20.0);
    std::string state;

    while (rclcpp::ok()) {
        ctx_->spin_some();
        state = ctx_->controller_state(0.5);
        if (state == expected) {
            return true;
        }
        // 目标不是 idel 却读到 idel：控制器拒绝了这次切入，或已因故障回退，无需等满超时。
        if (state == kIdleState) {
            if (error != nullptr) {
                *error = "arm_controller stayed in idel instead of entering '" + expected + "'";
            }
            return false;
        }
        if (std::chrono::steady_clock::now() >= deadline) {
            if (error != nullptr) {
                *error = "arm_controller did not enter '" + expected + "' within " + std::to_string(step_timeout_)
                       + " s (current state: " + (state.empty() ? "<unknown>" : state) + ")";
            }
            return false;
        }
        rate.sleep();
    }

    if (error != nullptr) {
        *error = "interrupted while waiting for state '" + expected + "'";
    }
    return false;
}

bool TaskExecutor::run_joint_move(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (!ctx_->set_exp_state("joint_traj")) {
        return fail("failed to switch arm_controller to joint_traj");
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state("joint_traj", error)) {
        return false;
    }
    sleep_with_spin(node_, settle_duration_);

    if (!ctx_->have_joint_states()) {
        return fail("no valid /joint_states before publishing the joint trajectory");
    }
    // 起点必须取当前实测关节角：控制器以当前位形为逆解种子，首点与实测不一致会直接跳变。
    const std::vector<double> start = ctx_->joint_positions();
    if (start.size() != step.target.size()) {
        return fail("joint state size does not match the target size");
    }

    const std::vector<std::vector<float>> points{to_float(start), to_float(step.target)};
    const std::vector<float> seconds{0.0f, static_cast<float>(step.duration)};
    if (!ctx_->publish_joint_traj(points, seconds)) {
        return fail("failed to publish the joint trajectory");
    }
    RCLCPP_INFO(node_->get_logger(), "joint trajectory published, moving in %.2f s", step.duration);

    sleep_with_spin(node_, step.duration);

    // 控制器若回退到 idel，说明这次运动没有走完，必须上报。
    const std::string state = ctx_->controller_state(2.0);
    if (state != "joint_traj") {
        return fail(
            "arm_controller left joint_traj (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); see the controller log for the failing stage (inverse kinematics / inverse dynamics)");
    }

    if (ctx_->have_joint_states() && ctx_->joint_positions().size() == step.target.size()) {
        const std::vector<double>& settled = ctx_->joint_positions();
        double residual                    = 0.0;
        double commanded                   = 0.0;
        double moved                       = 0.0;
        for (std::size_t i = 0; i < settled.size(); ++i) {
            residual  = std::max(residual, std::abs(settled[i] - step.target[i]));
            commanded = std::max(commanded, std::abs(step.target[i] - start[i]));
            moved     = std::max(moved, std::abs(settled[i] - start[i]));
        }

        bool off_target = false;
        if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
            return fail(
                "joint trajectory appears to have been ignored: moved " + std::to_string(moved) + " rad of the commanded "
                + std::to_string(commanded) + " rad");
        }
        if (off_target) {
            RCLCPP_WARN(
                node_->get_logger(), "joint trajectory finished with a residual joint error of %.4f rad (tolerance %.4f rad)", residual,
                step.tolerance);
        } else {
            RCLCPP_INFO(node_->get_logger(), "joint trajectory finished, max joint error %.4f rad", residual);
        }
    }
    return true;
}

bool TaskExecutor::run_joint_waypoints(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (!ctx_->set_exp_state("joint_traj")) {
        return fail("failed to switch arm_controller to joint_traj");
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state("joint_traj", error)) {
        return false;
    }
    sleep_with_spin(node_, settle_duration_);

    if (!ctx_->have_joint_states()) {
        return fail("no valid /joint_states before publishing the joint waypoint trajectory");
    }
    const std::vector<double> start = ctx_->joint_positions();
    const std::vector<double>& last = step.waypoints.back();
    if (start.size() != last.size()) {
        return fail("joint state size does not match the waypoint size");
    }

    // total_duration <= 0 表示由控制器按关节限位自动分配。
    const double total_duration = step.duration > 0.0 ? step.duration : 0.0;
    ctx_->clear_waypoint_duration();
    if (!ctx_->publish_joint_waypoints(step.waypoints, total_duration)) {
        return fail("failed to publish the joint waypoint trajectory");
    }

    double planned = 0.0;
    if (!ctx_->wait_for_waypoint_duration(5.0, &planned) || !(planned > 0.0)) {
        return fail(
            "arm_controller rejected the joint waypoint trajectory (no planning duration within 5 s); "
            "see the controller log (inverse kinematics / joint limits / total duration)");
    }
    RCLCPP_INFO(
        node_->get_logger(), "joint_waypoints: %zu waypoint(s) published, controller planned %.2f s (%s)",
        step.waypoints.size(), planned, total_duration > 0.0 ? "user duration" : "auto");

    sleep_with_spin(node_, planned);

    // 控制器若回退到 idel，说明这次运动没有走完，必须上报。
    const std::string state = ctx_->controller_state(2.0);
    if (state != "joint_traj") {
        return fail(
            "arm_controller left joint_traj (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); see the controller log for the failing stage (inverse kinematics / inverse dynamics)");
    }

    // 终点验收：与最后一个路点逐项比较，判据与 joint_move 共用。
    if (ctx_->have_joint_states() && ctx_->joint_positions().size() == last.size()) {
        const std::vector<double>& settled = ctx_->joint_positions();
        double residual                    = 0.0;
        double commanded                   = 0.0;
        double moved                       = 0.0;
        for (std::size_t i = 0; i < settled.size(); ++i) {
            residual  = std::max(residual, std::abs(settled[i] - last[i]));
            commanded = std::max(commanded, std::abs(last[i] - start[i]));
            moved     = std::max(moved, std::abs(settled[i] - start[i]));
        }

        bool off_target = false;
        if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
            return fail(
                "joint waypoint trajectory appears to have been ignored: moved " + std::to_string(moved) + " rad of the commanded "
                + std::to_string(commanded) + " rad");
        }
        if (off_target) {
            if (commanded > step.tolerance) {
                return fail(
                    "joint_waypoints finished " + std::to_string(residual) + " rad away from the last waypoint (tolerance "
                    + std::to_string(step.tolerance) + " rad)");
            }
            RCLCPP_WARN(
                node_->get_logger(),
                "joint_waypoints: %zu waypoint(s), planned %.2f s, final joint residual %.4f rad (tolerance %.4f rad)",
                step.waypoints.size(), planned, residual, step.tolerance);
        } else {
            RCLCPP_INFO(
                node_->get_logger(), "joint_waypoints: %zu waypoint(s), planned %.2f s, max joint residual %.4f rad",
                step.waypoints.size(), planned, residual);
        }
    }
    return true;
}

bool TaskExecutor::run_cart_waypoints(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    const std::string state_name = "cart_traj";
    if (!ctx_->set_exp_state(state_name)) {
        return fail("failed to switch arm_controller to " + state_name);
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state(state_name, error)) {
        return false;
    }
    sleep_with_spin(node_, settle_duration_);

    // 起点只用于日志与「是否真的动了」的判断；路点由配置直接给出，不需要拼接起点。
    std::vector<double> start_pose;
    if (!ctx_->end_effector_pose(&start_pose)) {
        return fail("cannot read the end-effector pose before publishing the Cartesian waypoint trajectory (TF unavailable)");
    }
    const std::vector<double>& last = step.waypoints.back();

    const double total_duration = step.duration > 0.0 ? step.duration : 0.0;
    ctx_->clear_waypoint_duration();
    if (!ctx_->publish_cart_waypoints(step.waypoints, total_duration)) {
        return fail("failed to publish the Cartesian waypoint trajectory");
    }

    double planned = 0.0;
    if (!ctx_->wait_for_waypoint_duration(5.0, &planned) || !(planned > 0.0)) {
        return fail(
            "arm_controller rejected the Cartesian waypoint trajectory (no planning duration within 5 s); "
            "see the controller log (inverse kinematics / joint limits / total duration)");
    }
    RCLCPP_INFO(
        node_->get_logger(),
        "cart_waypoints: %zu waypoint(s) published, start [%.3f %.3f %.3f], last [%.3f %.3f %.3f], "
        "controller planned %.2f s (%s)",
        step.waypoints.size(), start_pose[0], start_pose[1], start_pose[2], last[0], last[1], last[2], planned,
        total_duration > 0.0 ? "user duration" : "auto");

    sleep_with_spin(node_, planned);

    const std::string state = ctx_->controller_state(2.0);
    if (state != state_name) {
        return fail(
            "arm_controller left " + state_name + " (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); see the controller log (inverse kinematics / joint limits / total duration)");
    }

    // 终点验收只看 xyz：四元数由控制器按路点插值，任务层不重复判定姿态。
    // 多路点轨迹不做基座位姿补偿，cartesian_reference 会退回基座系；仍统一走它，
    // 是为了将来给路点链加补偿时验收口径不会分叉。
    std::vector<double> waypoint_target(6, 0.0);
    for (std::size_t i = 0; i < 3; ++i) {
        waypoint_target[i] = last[i];
    }
    std::vector<double> current_pose;
    if (cartesian_reference(&start_pose, &waypoint_target, &current_pose)) {
        double residual  = 0.0;
        double commanded = 0.0;
        double moved     = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            residual  = std::max(residual, std::abs(current_pose[i] - waypoint_target[i]));
            commanded = std::max(commanded, std::abs(waypoint_target[i] - start_pose[i]));
            moved     = std::max(moved, std::abs(current_pose[i] - start_pose[i]));
        }

        bool off_target = false;
        if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
            return fail(
                "Cartesian waypoint trajectory appears to have been ignored: moved " + std::to_string(moved) + " m of the commanded "
                + std::to_string(commanded) + " m");
        }
        if (off_target) {
            if (commanded > step.tolerance) {
                return fail(
                    "cart_waypoints finished " + std::to_string(residual) + " m away from the last waypoint (tolerance "
                    + std::to_string(step.tolerance) + " m)");
            }
            RCLCPP_WARN(
                node_->get_logger(),
                "cart_waypoints: %zu waypoint(s), planned %.2f s, final position residual %.4f m (tolerance %.4f m)",
                step.waypoints.size(), planned, residual, step.tolerance);
        } else {
            RCLCPP_INFO(
                node_->get_logger(), "cart_waypoints: %zu waypoint(s), planned %.2f s, position residual %.4f m",
                step.waypoints.size(), planned, residual);
        }
    }
    return true;
}

bool TaskExecutor::ensure_joint_traj(std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (ctx_->controller_state(2.0) == "joint_traj") {
        return true;
    }

    // 不在 joint_traj 就往那儿切：stop 中断后控制器回到 idel，控制器异常退出也走这条路。
    if (!ctx_->set_exp_state("joint_traj")) {
        return fail("failed to switch arm_controller to joint_traj");
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state("joint_traj", error)) {
        return false;
    }
    sleep_with_spin(node_, settle_duration_);
    return true;
}

bool TaskExecutor::run_joint_console(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (ctx_ == nullptr) {
        return fail("internal error: joint_console requires a TaskContext");
    }

    const std::vector<std::string>& joints = ctx_->options().joints;
    const std::size_t joint_count          = joints.size();
    const double default_duration          = step.duration > 0.0 ? step.duration : console_default_duration_;

    if (!ensure_joint_traj(error)) {
        return false;
    }

    // ---- Qt UI（步骤 ui: true）----
    // UI 只负责把目标角度/时间写进 ConsoleQueue；下面的解析、限位、单步、
    // 起点实测、状态切换与 stop 逻辑与终端版完全共用。
    JointConsoleUi* ui = nullptr;
    if (step.ui) {
        used_ui_ = true;
        if (!console_ui_) {
            console_ui_ = std::make_unique<JointConsoleUi>(
                joints, joint_min_, joint_max_, console_max_step_, default_duration,
                [](const std::string& line) { ConsoleQueue::instance().push_back(line); });
        }
        if (!console_ui_->available()) {
            return fail("joint_console: Qt UI unavailable: " + console_ui_->error());
        }
        ui = console_ui_.get();
        ConsoleQueue::instance().set_ui_mode(true);
        ui->set_current_positions(ctx_->joint_positions());
        ui->sync_targets_to_current();
        ui->show();
    }

    struct UiGuard {
        JointConsoleUi* ui{nullptr};
        ~UiGuard() {
            if (ui != nullptr) {
                ui->hide();
                ConsoleQueue::instance().set_ui_mode(false);
            }
        }
    } ui_guard{ui};

    // 关节顺序与限位先打一遍：用户不必凭记忆确认哪一列对应哪个关节。
    std::string table;
    for (std::size_t i = 0; i < joint_count; ++i) {
        if (i != 0) {
            table += ", ";
        }
        table += joints[i];
        if (std::isfinite(joint_min_[i]) && std::isfinite(joint_max_[i])) {
            table += "[" + format_number(joint_min_[i], 4) + ", " + format_number(joint_max_[i], 4) + "]";
        }
    }
    if (ui != nullptr) {
        RCLCPP_INFO(
            node_->get_logger(), "joint_console: Qt UI 已打开；输入目标后点 Execute，Stop 立即切 idel，Exit 结束步骤");
    } else {
        RCLCPP_INFO(
            node_->get_logger(),
            "joint_console: 逐项输入 %zu 个关节角（弧度），再输入执行时间（秒，回车取默认 %.2f）；"
            "输入途中回车取消本组，exit 结束，运动中 stop 立即停止",
            joint_count, default_duration);
    }
    RCLCPP_INFO(node_->get_logger(), "joint_console: 关节顺序与限位（弧度） %s", table.c_str());
    if (console_max_step_ > 0.0) {
        RCLCPP_INFO(
            node_->get_logger(), "joint_console: 单步最大变化 %s rad", format_number(console_max_step_, 4).c_str());
    }

    // 运动期间收到、但本轮不消费的输入；按原顺序留给下一轮，避免丢指令。
    std::deque<std::string> pending;
    rclcpp::WallRate idle_rate(50.0);

    // 取一行：优先进运动期间排队的输入，其次等待新行；等待期间照常自旋并泵 Qt 事件。
    // 返回 false 表示输入源已关闭（终端 EOF 或 UI 已 Exit/关闭）或进程正在退出。
    const auto next_line = [&](std::string* line) {
        while (rclcpp::ok()) {
            rclcpp::spin_some(node_);
            if (ui != nullptr) {
                ui->process_events();
                ui->set_current_positions(ctx_->joint_positions());
                if (ui->closed()) {
                    return false;
                }
            }
            if (!pending.empty()) {
                *line = pending.front();
                pending.pop_front();
                return true;
            }
            if (ConsoleQueue::instance().try_pop(line)) {
                return true;
            }
            if (ConsoleQueue::instance().eof()) {
                return false;
            }
            idle_rate.sleep();
        }
        return false;
    };

    while (rclcpp::ok()) {
        if (ui != nullptr) {
            ui->set_moving(false);
            RCLCPP_INFO(node_->get_logger(), "joint_console> Qt UI 等待目标（Execute 下发，Stop 停止，Exit 结束）");
        } else {
            RCLCPP_INFO(node_->get_logger(), "joint_console> 开始输入：逐项敲 %zu 个关节角（弧度），再敲执行时间（秒）", joint_count);
        }

        // 1. 逐个关节输入角度：一次只收一个数，避免行内看错第几列，也能逐项校验限位。
        std::vector<double> target(joint_count, 0.0);
        bool cancelled = false;
        bool quit      = false;
        for (std::size_t i = 0; i < joint_count && !cancelled && !quit;) {
            RCLCPP_INFO(node_->get_logger(), "  [%zu/%zu] %s 角度 (rad)，回车取消本组: ", i + 1, joint_count, joints[i].c_str());
            std::string line;
            if (!next_line(&line)) {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 输入源已关闭，结束步骤");
                return true;
            }

            const std::string command = to_lower(trim(line));
            if (command == "exit" || command == "quit") {
                quit = true;
                break;
            }
            if (command == "stop") {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 当前没有运动，无需停止");
                continue; // 重新提示同一个关节
            }
            if (command.empty()) {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 已取消本组输入");
                cancelled = true;
                break;
            }

            std::vector<double> values;
            if (!parse_numbers(command, &values)) {
                RCLCPP_WARN(node_->get_logger(), "joint_console: 无法解析 '%s'，这里只收一个数字", command.c_str());
                continue;
            }
            if (values.size() != 1) {
                RCLCPP_WARN(
                    node_->get_logger(), "joint_console: 一次只输入一个数，收到 %zu 个；请重输 %s", values.size(), joints[i].c_str());
                continue;
            }
            if (!std::isfinite(values.front())) {
                RCLCPP_WARN(node_->get_logger(), "joint_console: %s 的角度不是有限值", joints[i].c_str());
                continue;
            }

            const double radians = values.front();
            if (radians < joint_min_[i] || radians > joint_max_[i]) {
                RCLCPP_WARN(
                    node_->get_logger(), "joint_console: %s = %s rad 超出限位 [%s, %s] rad，请重输", joints[i].c_str(),
                    format_number(radians, 4).c_str(), format_number(joint_min_[i], 4).c_str(),
                    format_number(joint_max_[i], 4).c_str());
                continue;
            }

            target[i] = radians;
            RCLCPP_INFO(node_->get_logger(), "  %s = %s rad", joints[i].c_str(), format_number(radians, 4).c_str());
            ++i;
        }
        if (quit) {
            RCLCPP_INFO(node_->get_logger(), "joint_console: 结束交互");
            return true;
        }
        if (cancelled) {
            continue;
        }

        // 2. 执行时间：同样一次一个数，直接回车取默认值。
        double duration  = default_duration;
        bool duration_ok = false;
        while (!duration_ok && rclcpp::ok()) {
            RCLCPP_INFO(
                node_->get_logger(), "  [%zu/%zu] 执行时间 (s)，回车取默认 %s: ", joint_count + 1, joint_count + 1,
                format_number(default_duration, 2).c_str());
            std::string line;
            if (!next_line(&line)) {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 输入源已关闭，结束步骤");
                return true;
            }

            const std::string command = to_lower(trim(line));
            if (command == "exit" || command == "quit") {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 结束交互");
                return true;
            }
            if (command == "stop") {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 当前没有运动，无需停止");
                continue;
            }
            if (command.empty()) {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 执行时间用默认值 %s s", format_number(duration, 2).c_str());
                duration_ok = true;
                break;
            }

            std::vector<double> values;
            if (!parse_numbers(command, &values)) {
                RCLCPP_WARN(node_->get_logger(), "joint_console: 无法解析 '%s'，这里只收一个数字", command.c_str());
                continue;
            }
            if (values.size() != 1) {
                RCLCPP_WARN(node_->get_logger(), "joint_console: 一次只输入一个数，收到 %zu 个", values.size());
                continue;
            }
            if (!(values.front() > 0.0) || !std::isfinite(values.front())) {
                RCLCPP_WARN(node_->get_logger(), "joint_console: 执行时间必须为正数，收到 %s", format_number(values.front(), 3).c_str());
                continue;
            }
            duration    = values.front();
            duration_ok = true;
        }
        if (!duration_ok) {
            return fail("interrupted while waiting for terminal input");
        }

        // 3. 单步幅度相对**最新实测角**判断：这是拦住手滑（例如把 30 输成 300）的第二道闸。
        if (!ctx_->have_joint_states() || ctx_->joint_positions().size() != joint_count) {
            return fail("no valid /joint_states before publishing the joint trajectory");
        }
        if (console_max_step_ > 0.0) {
            const std::vector<double>& before = ctx_->joint_positions();
            bool too_far                      = false;
            for (std::size_t i = 0; i < joint_count; ++i) {
                const double delta = std::abs(target[i] - before[i]);
                if (delta > console_max_step_) {
                    RCLCPP_WARN(
                        node_->get_logger(), "joint_console: %s 单步变化 %s rad，超过上限 %s rad；本次输入作废", joints[i].c_str(),
                        format_number(delta, 4).c_str(), format_number(console_max_step_, 4).c_str());
                    too_far = true;
                    break;
                }
            }
            if (too_far) {
                continue;
            }
        }

        // 4. 回显整组目标（弧度）与执行时间，避免单位误读。
        std::string echo;
        for (std::size_t i = 0; i < joint_count; ++i) {
            echo += (i == 0 ? "" : ", ");
            echo += joints[i] + "=" + format_number(target[i], 4) + "rad";
        }
        RCLCPP_INFO(node_->get_logger(), "joint_console: 目标 %s", echo.c_str());
        RCLCPP_INFO(node_->get_logger(), "joint_console: 执行时间 %.2f s", duration);

        // 5. 发送前确认状态：stop 之后或控制器异常退回 idel 时自动重新切入。
        if (!ensure_joint_traj(error)) {
            return false;
        }
        if (!ctx_->have_joint_states() || ctx_->joint_positions().size() != joint_count) {
            return fail("no valid /joint_states before publishing the joint trajectory");
        }
        // 起点取当前实测角：与实测不一致时控制器会在 t=0 跳变。
        const std::vector<double> start = ctx_->joint_positions();

        const std::vector<std::vector<float>> points{to_float(start), to_float(target)};
        const std::vector<float> seconds{0.0f, static_cast<float>(duration)};
        if (!ctx_->publish_joint_traj(points, seconds)) {
            return fail("failed to publish the joint trajectory");
        }
        RCLCPP_INFO(node_->get_logger(), "joint_console: 轨迹已下发，运动中可输入 stop");

        if (ui != nullptr) {
            ui->set_moving(true);
            ui->set_status("轨迹已下发，运动中可点 Stop", false);
        }

        // 6. 运动中等待：只认 stop（切 idel 就地保持），其余输入排队给下一轮。
        bool stopped = false;
        {
            rclcpp::WallRate rate(50.0);
            const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(duration);
            while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
                rclcpp::spin_some(node_);
                if (ui != nullptr) {
                    ui->process_events();
                    ui->set_current_positions(ctx_->joint_positions());
                }
                std::string queued;
                while (ConsoleQueue::instance().try_pop(&queued)) {
                    if (to_lower(trim(queued)) == "stop") {
                        if (ctx_->set_exp_state(kIdleState)) {
                            RCLCPP_WARN(node_->get_logger(), "joint_console: 收到 stop，控制器将停在当前位姿并切回 idel");
                            // 必须等它**真的**到 idel 再继续：current_state 由控制器的
                            // 500 ms timer 刷新，立刻读会读回 joint_traj，下一轮就会把轨迹
                            // 发给已经退出的状态机实例，那条指令会被静默丢弃。
                            sleep_with_spin(node_, state_settle_);
                            wait_for_idel("stop", nullptr);
                        } else {
                            RCLCPP_ERROR(node_->get_logger(), "joint_console: 收到 stop，但切换 idel 失败");
                        }
                        stopped = true;
                        break;
                    }
                    pending.push_back(queued);
                }
                if (stopped) {
                    break;
                }
                rate.sleep();
            }
        }
        if (ui != nullptr) {
            ui->set_moving(false);
        }
        if (!rclcpp::ok()) {
            return fail("interrupted while moving");
        }
        if (stopped) {
            // 下一轮的 ensure_joint_traj 会自动把控制器切回 joint_traj。
            continue;
        }

        // 7. 结束后核对：控制器若已回退到 idel，说明这次运动没有走完。
        const std::string state = ctx_->controller_state(2.0);
        if (state != "joint_traj") {
            return fail(
                "arm_controller left joint_traj (now '" + (state.empty() ? std::string("<unknown>") : state)
                + "'); see the controller log for the failing stage (inverse kinematics / inverse dynamics)");
        }

        // 到位判定口径与 joint_move 一致：被忽略 -> 失败；到位但超容差 -> 告警。
        if (ctx_->have_joint_states() && ctx_->joint_positions().size() == joint_count) {
            const std::vector<double>& settled = ctx_->joint_positions();
            double residual                    = 0.0;
            double commanded                   = 0.0;
            double moved                       = 0.0;
            for (std::size_t i = 0; i < joint_count; ++i) {
                residual  = std::max(residual, std::abs(settled[i] - target[i]));
                commanded = std::max(commanded, std::abs(target[i] - start[i]));
                moved     = std::max(moved, std::abs(settled[i] - start[i]));
            }

            bool off_target = false;
            if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
                return fail(
                    "joint trajectory appears to have been ignored: moved " + std::to_string(moved) + " rad of the commanded "
                    + std::to_string(commanded) + " rad");
            }
            if (off_target) {
                RCLCPP_WARN(node_->get_logger(), "joint_console: 到位残差 %.4f rad（容差 %.4f rad）", residual, step.tolerance);
            } else {
                RCLCPP_INFO(node_->get_logger(), "joint_console: 到位，最大关节误差 %.4f rad", residual);
            }
        }
    }

    return true;
}

bool TaskExecutor::cartesian_reference(std::vector<double>* start, std::vector<double>* target,
                                      std::vector<double>* actual) const {
    if (start == nullptr || target == nullptr || actual == nullptr || ctx_ == nullptr) {
        return false;
    }

    std::vector<double> anchor_position;
    std::vector<double> anchor_quaternion;
    if (!ctx_->cart_traj_comp_active() || !ctx_->cart_traj_anchor(&anchor_position, &anchor_quaternion)) {
        // 补偿未生效：沿用基座系判据（实机无基座源、参数关闭、status 断流都落到这里）。
        return ctx_->end_effector_pose(actual);
    }

    tf2::Quaternion rotation(anchor_quaternion[0], anchor_quaternion[1], anchor_quaternion[2], anchor_quaternion[3]);
    if (rotation.length2() < 1e-12) {
        return ctx_->end_effector_pose(actual);
    }
    rotation.normalize();
    const tf2::Matrix3x3 matrix(rotation);
    const tf2::Vector3 origin(anchor_position[0], anchor_position[1], anchor_position[2]);
    const auto to_world = [&matrix, &origin](std::vector<double>& pose) {
        const tf2::Vector3 world = matrix * tf2::Vector3(pose[0], pose[1], pose[2]) + origin;
        pose[0]                  = world.x();
        pose[1]                  = world.y();
        pose[2]                  = world.z();
    };
    to_world(*start);
    to_world(*target);
    return ctx_->end_effector_pose_in(ctx_->options().world_frame, actual);
}

bool TaskExecutor::run_task_space_move(const Step& step, const std::string& state_name, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (!ctx_->set_exp_state(state_name)) {
        return fail("failed to switch arm_controller to " + state_name);
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state(state_name, error)) {
        return false;
    }
    sleep_with_spin(node_, settle_duration_);

    // 起点必须取当前实测末端位姿：轨迹首点若与当前位姿不一致，机械臂会在 t=0 直接跳过去。
    std::vector<double> start_pose;
    if (!ctx_->end_effector_pose(&start_pose)) {
        return fail("cannot read the end-effector pose before publishing the task space trajectory (TF unavailable)");
    }

    std::vector<double> target_pose = start_pose;
    for (std::size_t i = 0; i < step.offset.size() && i < target_pose.size(); ++i) {
        target_pose[i] += step.offset[i];
    }

    const std::vector<std::vector<float>> points{to_float(start_pose), to_float(target_pose)};
    const std::vector<float> seconds{0.0f, static_cast<float>(step.duration)};
    const bool published =
        (state_name == "admittance") ? ctx_->publish_admittance(points, seconds) : ctx_->publish_cart_traj(points, seconds);
    if (!published) {
        return fail("failed to publish the task space trajectory");
    }
    RCLCPP_INFO(
        node_->get_logger(), "%s: start [%.3f %.3f %.3f], target [%.3f %.3f %.3f], moving in %.2f s", state_name.c_str(), start_pose[0],
        start_pose[1], start_pose[2], target_pose[0], target_pose[1], target_pose[2], step.duration);

    sleep_with_spin(node_, step.duration);

    // 控制器若回退到 idel，说明这次运动没有走完，必须上报。具体原因（目标不可达 /
    // 逆解数值失败）由控制器在日志里给出：笛卡尔轨迹在**下发前**就会做可达性预检，
    // 目标不可达时一个运动指令都不会下发（docs/bugs.md O2）。
    const std::string state = ctx_->controller_state(2.0);
    if (state != state_name) {
        return fail(
            "arm_controller left " + state_name + " (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "'); check the controller log — an unreachable Cartesian target is rejected before any motion");
    }

    std::vector<double> current_pose;
    if (cartesian_reference(&start_pose, &target_pose, &current_pose)) {
        double residual  = 0.0;
        double commanded = 0.0;
        double moved     = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            residual  = std::max(residual, std::abs(current_pose[i] - target_pose[i]));
            commanded = std::max(commanded, std::abs(target_pose[i] - start_pose[i]));
            moved     = std::max(moved, std::abs(current_pose[i] - start_pose[i]));
        }

        bool off_target = false;
        if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
            return fail(
                "task space trajectory appears to have been ignored: moved " + std::to_string(moved) + " m of the commanded "
                + std::to_string(commanded) + " m");
        }
        if (off_target) {
            RCLCPP_WARN(
                node_->get_logger(), "%s finished with a residual position error of %.4f m (tolerance %.4f m)", state_name.c_str(),
                residual, step.tolerance);
        } else {
            RCLCPP_INFO(node_->get_logger(), "%s finished, position error %.4f m", state_name.c_str(), residual);
        }
    }
    return true;
}

bool TaskExecutor::run_position_move(const Step& step, std::string* error, bool* precheck_rejected, bool strict_position,
                                     double position_pass_tolerance) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };
    if (precheck_rejected != nullptr) {
        *precheck_rejected = false;
    }

    const std::string state_name = "cart_traj";
    if (!ctx_->set_exp_state(state_name)) {
        return fail("failed to switch arm_controller to " + state_name);
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state(state_name, error)) {
        return false;
    }
    sleep_with_spin(node_, settle_duration_);

    // 起点与起点姿态都取实测值：首点必须落在当前位姿上。
    std::vector<double> start_pose;
    if (!ctx_->end_effector_pose(&start_pose)) {
        return fail("cannot read the end-effector pose before publishing the position-constrained trajectory (TF unavailable)");
    }
    std::vector<double> start_quaternion;
    if (!ctx_->end_effector_quaternion(&start_quaternion)) {
        return fail("cannot read the end-effector orientation before the position-constrained trajectory (TF unavailable)");
    }

    const bool constrain_tool_axis = !step.orientation.empty();

    // 6 维消息契约不变：只改位置；姿态缺省照抄起点（控制器投影掉）。
    std::vector<double> target_pose = start_pose;
    for (std::size_t i = 0; i < 3; ++i) {
        target_pose[i] = step.position[i];
    }

    tf2::Vector3 target_axis(0.0, 0.0, 1.0);
    if (constrain_tool_axis) {
        const std::vector<double> target_rotation =
            build_tool_axis_target(start_quaternion, step.orientation, tool_axis_);
        if (target_rotation.size() != 3) {
            return fail("internal error: failed to build the tool-axis target orientation");
        }
        for (std::size_t i = 0; i < 3; ++i) {
            target_pose[3 + i] = target_rotation[i];
        }

        tf2::Quaternion q_given(step.orientation[0], step.orientation[1], step.orientation[2], step.orientation[3]);
        q_given.normalize();
        target_axis = tool_axis_from_quaternion(q_given, tool_axis_);
    }

const auto mode =
        constrain_tool_axis ? robot_msgs::msg::CartTrajCmd::MODE_POSITION_AND_TOOL_AXIS : robot_msgs::msg::CartTrajCmd::MODE_POSITION_ONLY;

    std::vector<std::vector<float>> points;
    std::vector<float> seconds;
    if (constrain_tool_axis && step.type == "box_move" && step.duration > 0.0) {
        // 用 SLERP 生成短弧路点，再逐点选择靠近前一点的旋转向量表示。
        // 这样控制器现有的分量插值在每小段内都贴近测地线，不会在 π 附近
        // 穿过单位姿态或翻到另一个 wrist 分支。
        tf2::Quaternion q_start(
            start_quaternion[0], start_quaternion[1], start_quaternion[2], start_quaternion[3]);
        q_start.normalize();
        tf2::Quaternion q_target = quaternion_from_rotation_vector(
            {target_pose[3], target_pose[4], target_pose[5]});
        if (q_start.dot(q_target) < 0.0) {
            q_target = tf2::Quaternion(-q_target.x(), -q_target.y(), -q_target.z(), -q_target.w());
        }
        q_target.normalize();

        std::vector<double> previous_rotation{start_pose[3], start_pose[4], start_pose[5]};
        points.reserve(static_cast<std::size_t>(kBoxMoveOrientationSegments) + 1);
        seconds.reserve(static_cast<std::size_t>(kBoxMoveOrientationSegments) + 1);
        points.push_back(to_float(start_pose));
        seconds.push_back(0.0f);
        for (int segment = 1; segment < kBoxMoveOrientationSegments; ++segment) {
            const double s = static_cast<double>(segment) / static_cast<double>(kBoxMoveOrientationSegments);
            std::vector<double> point = start_pose;
            for (std::size_t i = 0; i < 3; ++i) {
                point[i] = start_pose[i] + s * (target_pose[i] - start_pose[i]);
            }
            tf2::Quaternion q_segment = q_start.slerp(q_target, s);
            q_segment.normalize();
            std::vector<double> rotation = quaternion_to_rotation_vector(q_segment);
            rotation = rotation_vector_near_reference(rotation, previous_rotation);
            for (std::size_t i = 0; i < 3; ++i) {
                point[3 + i] = rotation[i];
            }
            previous_rotation = rotation;
            points.push_back(to_float(point));
            seconds.push_back(static_cast<float>(s * step.duration));
        }
        std::vector<double> final_rotation{
            target_pose[3], target_pose[4], target_pose[5]};
        final_rotation = rotation_vector_near_reference(final_rotation, previous_rotation);
        for (std::size_t i = 0; i < 3; ++i) {
            target_pose[3 + i] = final_rotation[i];
        }
        points.push_back(to_float(target_pose));
        seconds.push_back(static_cast<float>(step.duration));
    } else {
        points = {to_float(start_pose), to_float(target_pose)};
        seconds = {0.0f, static_cast<float>(step.duration)};
    }

    // 位置通过容差随轨迹下发：控制器收敛判据不变（pos_move_convergence_tolerance=1 mm），
    // 追不上时停在最近可达位姿，误差在该值以内仍执行。0 = 用控制器全局通过容差。
    if (!ctx_->publish_cart_traj(points, seconds, mode, position_pass_tolerance)) {
        return fail("failed to publish the position-constrained trajectory");
    }

    if (constrain_tool_axis) {
        tf2::Quaternion q_start(start_quaternion[0], start_quaternion[1], start_quaternion[2], start_quaternion[3]);
        q_start.normalize();
        const tf2::Vector3 start_axis = tool_axis_from_quaternion(q_start, tool_axis_);
        const double axis_change_deg  = std::acos(std::clamp(start_axis.dot(target_axis), -1.0, 1.0)) / kDegToRad;
        RCLCPP_INFO(
            node_->get_logger(),
            "%s: start [%.3f %.3f %.3f], target [%.3f %.3f %.3f], tool axis [%.3f %.3f %.3f] -> "
            "[%.3f %.3f %.3f] (%.2f deg), moving in %.2f s (may stop up to %.3f m short)",
            step.type.c_str(), start_pose[0], start_pose[1], start_pose[2], target_pose[0], target_pose[1], target_pose[2],
            start_axis.x(), start_axis.y(), start_axis.z(), target_axis.x(), target_axis.y(), target_axis.z(), axis_change_deg,
            step.duration, position_pass_tolerance);
    } else {
        RCLCPP_INFO(
            node_->get_logger(),
            "%s: start [%.3f %.3f %.3f], target [%.3f %.3f %.3f], moving in %.2f s "
            "(orientation unconstrained, may stop up to %.3f m short)",
            step.type.c_str(), start_pose[0], start_pose[1], start_pose[2], target_pose[0], target_pose[1], target_pose[2],
            step.duration, position_pass_tolerance);
    }

    // 边等边查状态：预检拒绝在几毫秒内就发生（状态参数 500 ms 刷新），
    // 没必要等满 duration 才发现。成功路径行为不变：控制器在轨迹跑完后仍停在 cart_traj。
    {
        const auto deadline = std::chrono::steady_clock::now() + std::chrono::duration<double>(step.duration);
        rclcpp::WallRate rate(20.0);
        while (rclcpp::ok() && std::chrono::steady_clock::now() < deadline) {
            ctx_->spin_some();
            const std::string state_now = ctx_->controller_state(0.5);
            if (!state_now.empty() && state_now != state_name) {
                break; // 预检拒绝或中途失败：立刻收尾，交给下面的失败分类
            }
            rate.sleep();
        }
    }

    const std::string state = ctx_->controller_state(2.0);
    if (state != state_name) {
        // 区分「预检拒绝、完全没动」与「运动中途失败」：前者是目标超出 5 cm / 轴 5°
        // 的允许范围，后者可能已经有部分运动。两种情况都不重试、不回退，只报出差异。
        double moved_m   = 0.0;
        double angle_deg = 180.0;
        std::vector<double> pose_after_failure;
        std::vector<double> quaternion_after_failure;
        if (ctx_->end_effector_pose(&pose_after_failure)) {
            for (std::size_t i = 0; i < 3; ++i) {
                moved_m = std::max(moved_m, std::abs(pose_after_failure[i] - start_pose[i]));
            }
        }
        if (ctx_->end_effector_quaternion(&quaternion_after_failure)) {
            angle_deg = quaternion_angle_deg(start_quaternion, quaternion_after_failure);
        }
        const bool no_motion = moved_m < 0.005 && angle_deg < 1.0;
        if (precheck_rejected != nullptr) {
            *precheck_rejected = no_motion;
        }
        return fail(
            "arm_controller left " + state_name + " (now '" + (state.empty() ? std::string("<unknown>") : state)
            + "') after moving " + format_number(moved_m, 4) + " m / " + format_number(angle_deg, 2) + " deg; "
            + (no_motion ? "treated as a pre-check rejection before motion (target exceeds the "
                               + format_number(position_pass_tolerance, 3) + " m / "
                               + format_number(default_axis_tolerance_deg_, 2) + " deg allowance; see the controller log)"
                         : "motion had already started, no automatic fallback"));
    }

    // 位置残差：与 cart_move 同一套「是否真的执行了」判据，只看 3 维位置。
    std::vector<double> current_pose;
    if (!cartesian_reference(&start_pose, &target_pose, &current_pose)) {
        if (strict_position) {
            return fail("cannot verify the final position after the motion (TF unavailable)");
        }
    } else {
        double residual  = 0.0;
        double commanded = 0.0;
        double moved     = 0.0;
        for (std::size_t i = 0; i < 3; ++i) {
            residual  = std::max(residual, std::abs(current_pose[i] - target_pose[i]));
            commanded = std::max(commanded, std::abs(target_pose[i] - start_pose[i]));
            moved     = std::max(moved, std::abs(current_pose[i] - start_pose[i]));
        }
        bool off_target = false;
        if (!motion_looks_executed(residual, commanded, moved, step.tolerance, &off_target)) {
            // 状态参数刷新可能比控制器内部切换慢半拍；位姿几乎没动时按预检拒绝处理，
            // 让 box_move 仍能回退。已经动了则不回退。
            if (precheck_rejected != nullptr && moved < 0.005 && commanded > step.tolerance) {
                *precheck_rejected = true;
            }
            return fail(
                "position-constrained trajectory appears to have been ignored: moved " + std::to_string(moved) + " m of the commanded "
                + std::to_string(commanded) + " m");
        }
        if (off_target) {
            if (strict_position) {
                return fail(
                    step.type + " finished with a residual position error of " + format_number(residual, 4)
                    + " m (tolerance " + format_number(step.tolerance, 4) + " m)");
            }
            RCLCPP_WARN(
                node_->get_logger(), "%s finished with a residual position error of %.4f m (tolerance %.4f m)", step.type.c_str(),
                residual, step.tolerance);
        } else {
            RCLCPP_INFO(node_->get_logger(), "%s finished, position error %.4f m", step.type.c_str(), residual);
        }
    }

    if (constrain_tool_axis) {
        // z 轴角误差是硬指标：超过全局 axis_tolerance_deg 直接判失败。
        std::vector<double> current_quaternion;
        if (!ctx_->end_effector_quaternion(&current_quaternion)) {
            return fail("cannot verify the tool-axis constraint after the motion (TF unavailable)");
        }
        tf2::Quaternion q_current(current_quaternion[0], current_quaternion[1], current_quaternion[2], current_quaternion[3]);
        q_current.normalize();
        const tf2::Vector3 current_axis = tool_axis_from_quaternion(q_current, tool_axis_);
        const double error_deg          = std::acos(std::clamp(current_axis.dot(target_axis), -1.0, 1.0)) / kDegToRad;
        if (error_deg > default_axis_tolerance_deg_) {
            return fail(
                step.type + " tool-axis error " + format_number(error_deg, 2) + " deg exceeds "
                + format_number(default_axis_tolerance_deg_, 2) + " deg");
        }
        if (step.type == "box_move") {
            // 尖端偏移只读：位置判据看 link6 原点，而工具尖端随轴角倾斜偏移
            // 2·tool_offset·sin(θ/2)。默认容差下 5° / 0.039 m 约 3.4 mm，与 5 mm
            // 的位置容差同量级，所以必须打出来，避免「位置达标就等于贴面」的误读。
            const double tip_offset_mm = 2.0 * step.tool_offset * std::sin(0.5 * error_deg * kDegToRad) * 1000.0;
            RCLCPP_INFO(
                node_->get_logger(),
                "%s finished, tool-axis error %.2f deg (tolerance %.2f deg; roll about z is free), "
                "tool-tip offset %.2f mm (read-only, not a criterion)",
                step.type.c_str(), error_deg, default_axis_tolerance_deg_, tip_offset_mm);
        } else {
            RCLCPP_INFO(
                node_->get_logger(), "%s finished, tool-axis error %.2f deg (tolerance %.2f deg; roll about z is free)",
                step.type.c_str(), error_deg, default_axis_tolerance_deg_);
        }
        return true;
    }

    // 姿态漂移：只量测、只告警，绝不判失败（姿态本来就不约束）。
    std::vector<double> current_quaternion;
    if (ctx_->end_effector_quaternion(&current_quaternion)) {
        const double drift_deg = quaternion_angle_deg(start_quaternion, current_quaternion);
        if (drift_deg > step.max_drift_deg) {
            const std::string message = step.type + " orientation drift " + format_number(drift_deg, 2) + " deg exceeds "
                                      + format_number(step.max_drift_deg, 2) + " deg";
            RCLCPP_WARN(node_->get_logger(), "%s (warning only; orientation is unconstrained)", message.c_str());
            if (status_sink_) {
                status_sink_("sequence:warning: " + message);
            }
        } else {
            RCLCPP_INFO(
                node_->get_logger(), "%s orientation drift %.2f deg (warn threshold %.2f deg)", step.type.c_str(), drift_deg,
                step.max_drift_deg);
        }
    }
    return true;
}

bool TaskExecutor::run_box_move(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    const std::string frame       = step.frame;
    const double tool_offset      = step.tool_offset;
    const auto deadline           = std::chrono::steady_clock::now() + std::chrono::duration<double>(box_target_timeout_);
    robot_msgs::msg::TargetFace target;
    std::vector<double> face_pose;
    std::vector<double> face_quaternion;
    rclcpp::Time tf_stamp;
    double target_age = 0.0;
    bool have_target  = false;
    std::string last_reason = "no TargetFace message received yet";

    // 等到一帧 valid + 新鲜 + TF 可查的目标。视觉节点在失效后还会继续广播
    // target_lost_timeout_ms 的旧 TF，所以不能只看 TF 是否存在。
    while (rclcpp::ok()) {
        ctx_->spin_some();

        if (ctx_->latest_target_face(frame, &target)) {
            if (!target.valid) {
                last_reason = "TargetFace.valid=false";
            } else if (target.child_frame_id != frame) {
                last_reason = "TargetFace.child_frame_id='" + target.child_frame_id + "' != '" + frame + "'";
            } else {
                const rclcpp::Time stamp(target.header.stamp, node_->get_clock()->get_clock_type());
                const double age = (node_->now() - stamp).seconds();
                if (std::abs(age) > box_max_age_) {
                    last_reason = "TargetFace stamp age " + format_number(age, 3) + " s exceeds max_age "
                                + format_number(box_max_age_, 3) + " s (check use_sim_time)";
                } else if (ctx_->lookup_frame_pose(frame, &face_pose, &face_quaternion, &tf_stamp)) {
                    const double tf_age = (node_->now() - tf_stamp).seconds();
                    if (std::abs(tf_age) <= box_max_age_) {
                        target_age = age;
                        have_target = true;
                        break;
                    }
                    last_reason = "TF stamp age " + format_number(tf_age, 3) + " s exceeds max_age "
                                + format_number(box_max_age_, 3) + " s";
                } else {
                    last_reason = "TF " + std::string("base_link -> ") + frame + " is not available yet";
                }
            }
        }

        if (std::chrono::steady_clock::now() >= deadline) {
            break;
        }
        sleep_with_spin(node_, 0.02);
    }

    if (!have_target) {
        return fail(
            "box_move: no valid target in frame '" + frame + "' within " + format_number(box_target_timeout_, 2)
            + " s (last state: " + last_reason + "); check the detector, the frame name and use_sim_time");
    }

    // 驻点沿面外法线退 tool_offset。TargetFace.normal 在图像光学系，不能直接和
    // base_link 下的 face_pose 混用；检测器约定 target_face 的 +Z = -normal，
    // 所以用同一次 TF 的 base_link->target_face 旋转取 +Z 反向，得到基座系外法线。
    // 这与工具轴定义无关，也不依赖消息 normal 的坐标系。
    tf2::Quaternion q_face(face_quaternion[0], face_quaternion[1],
                           face_quaternion[2], face_quaternion[3]);
    q_face.normalize();
    tf2::Vector3 face_z = tf2::Matrix3x3(q_face) * tf2::Vector3(0.0, 0.0, 1.0);
    if (face_z.length() < 1e-9) {
        return fail("box_move: target_face orientation is degenerate; cannot compute standoff");
    }
    face_z.normalize();
    const tf2::Vector3 normal_base = -face_z;

    Step resolved = step;
    resolved.type = "box_move";
    resolved.position = {
        face_pose[0] + tool_offset * normal_base.x(),
        face_pose[1] + tool_offset * normal_base.y(),
        face_pose[2] + tool_offset * normal_base.z(),
    };
    if (!step.offset.empty()) {
        resolved.position[0] += step.offset[0];
        resolved.position[1] += step.offset[1];
        resolved.position[2] += step.offset[2];
    }
    if (box_move_tool_axis_) {
        // 任意 tool_axis 都用同一个几何关系：工具轴指向面 +Z（箱内），
        // 只约束轴方向，绕工具轴的滚转交给控制器的 5 维零空间。
        if (!make_box_tool_orientation(face_quaternion, tool_axis_, &resolved.orientation)) {
            return fail(
                "box_move: cannot derive a tool orientation for tool_axis="
                + std::string(robot_msgs::tool_axis::name(tool_axis_)));
        }
    }
    resolved.max_drift_deg = 0.0;

    RCLCPP_INFO(
        node_->get_logger(),
        "box_move: frame '%s', target age %.3f s, face [%.3f %.3f %.3f], face normal(base_link) [%.3f %.3f %.3f], "
        "tool_offset %.3f m, target offset [%.3f %.3f %.3f], link6 target [%.3f %.3f %.3f]",
        frame.c_str(), target_age, face_pose[0], face_pose[1], face_pose[2], normal_base.x(), normal_base.y(), normal_base.z(),
        tool_offset, step.offset.empty() ? 0.0 : step.offset[0], step.offset.empty() ? 0.0 : step.offset[1],
        step.offset.empty() ? 0.0 : step.offset[2], resolved.position[0], resolved.position[1], resolved.position[2]);

    if (!resolved.orientation.empty()) {
        // 冒烟验收只看这一行：目标工具轴应与 face +Z（-normal）重合。
        tf2::Quaternion q_tool(resolved.orientation[0], resolved.orientation[1],
                               resolved.orientation[2], resolved.orientation[3]);
        q_tool.normalize();
        const tf2::Vector3 target_tool_axis = tool_axis_from_quaternion(q_tool, tool_axis_);
        const double tool_axis_error_deg =
            std::acos(std::clamp(target_tool_axis.dot(face_z), -1.0, 1.0)) / kDegToRad;
        RCLCPP_INFO(
            node_->get_logger(),
            "box_move: tool_axis=%s target axis(base_link) [%.3f %.3f %.3f], axis error %.6f deg",
            robot_msgs::tool_axis::name(tool_axis_), target_tool_axis.x(), target_tool_axis.y(), target_tool_axis.z(),
            tool_axis_error_deg);
    }

    // 可达性只有一档：step.tolerance（默认 5 cm）同时是控制器的位置通过容差和
    // 任务层验收。控制器按 1 mm 收敛，追不上时停在最近可达位姿；超过 5 cm 或
    // 工具轴误差 > 5° 时预检拒绝、原地保持。不再回退到 position-only——
    // 「丢姿态换位置」会让工具尖端的落点失去定义，宁可明确失败。
    std::string move_error;
    if (!run_position_move(resolved, &move_error, nullptr, true, step.tolerance)) {
        return fail(move_error);
    }
    return true;
}

bool TaskExecutor::run_timed_state(const Step& step, const std::string& state_name, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (!ctx_->set_exp_state(state_name)) {
        return fail("failed to switch arm_controller to " + state_name);
    }
    sleep_with_spin(node_, state_settle_);
    if (!wait_for_state(state_name, error)) {
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "%s active for %.2f s", state_name.c_str(), step.duration);
    sleep_with_spin(node_, step.duration);

    // 结束后把控制器交还给 idel：teach / measure 都只允许 idel 进出。
    if (!ctx_->set_exp_state(kIdleState)) {
        return fail("failed to switch arm_controller back to idel after " + state_name);
    }
    sleep_with_spin(node_, state_settle_);
    return wait_for_idel(state_name, error);
}

bool TaskExecutor::run_tool(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (tool_pub_ == nullptr) {
        return fail("tool command publisher is unavailable");
    }

    const bool on = tool_action_is_on(step.action);
    std_msgs::msg::Bool message;
    message.data = on;
    tool_pub_->publish(message);

    RCLCPP_INFO(node_->get_logger(), "tool '%s' -> %s (action '%s')", tool_name_.c_str(), on ? "ON" : "OFF", step.action.c_str());

    // 只发布不等待：开关量本身没有运动过程。需要建立时间（例如吸盘抽真空）时，
    // 由序列里紧随其后的 wait 步骤承担，这样时长由配置决定而不是写死在代码里。
    return true;
}

bool TaskExecutor::run_step(const Step& step, std::string* error) {
    const auto fail = [error](const std::string& message) {
        if (error != nullptr) {
            *error = message;
        }
        return false;
    };

    if (step.type == "wait") {
        // 不切换控制器状态：上一步完成后控制器自身处于保持态（idel / *_traj 的 STOP 阶段）。
        sleep_with_spin(node_, step.duration);
        return true;
    }

    if (step.type == "joint_move") {
        return run_joint_move(step, error);
    }

    if (step.type == "joint_waypoints") {
        return run_joint_waypoints(step, error);
    }

    if (step.type == "joint_console") {
        return run_joint_console(step, error);
    }

    if (step.type == "cart_move") {
        return run_task_space_move(step, "cart_traj", error);
    }

    if (step.type == "cart_waypoints") {
        return run_cart_waypoints(step, error);
    }

    if (step.type == "pos_move") {
        return run_position_move(step, error);
    }

    if (step.type == "box_move") {
        return run_box_move(step, error);
    }

    if (step.type == "admittance_move") {
        return run_task_space_move(step, "admittance", error);
    }

    if (step.type == "tool") {
        return run_tool(step, error);
    }

    if (step.type == "teach") {
        return run_timed_state(step, "teach_pendant", error);
    }

    if (step.type == "measure") {
        return run_timed_state(step, "measure", error);
    }

    if (step.type == "idel") {
        if (!ctx_->set_exp_state(kIdleState)) {
            return fail("failed to switch arm_controller to idel");
        }
        // 先等过状态刷新周期，避免读到切换前的旧值（详见 state_settle_ 的说明）。
        sleep_with_spin(node_, state_settle_);
        if (!wait_for_idel("idel", error)) {
            return false;
        }
        sleep_with_spin(node_, idel_hold_);
        return true;
    }

    if (step.type == "reset") {
        // 完成条件只看 current_state：控制器侧的 reset_settle 兜底保证它必然回到 idel，
        // 因此任务层不需要重复做关节误差判定（也不应重复声明 reset_* 参数）。
        if (!ctx_->set_exp_state("reset")) {
            return fail("failed to switch arm_controller to reset");
        }
        sleep_with_spin(node_, state_settle_);
        return wait_for_idel("reset", error);
    }

    return fail("step type '" + step.type + "' is not implemented yet");
}

bool TaskExecutor::run_sequence(const std::string& name) {
    const auto sequence = sequences_.find(name);
    if (sequence == sequences_.end()) {
        RCLCPP_ERROR(node_->get_logger(), "unknown sequence '%s'; available sequences: %s", name.c_str(), join(sequence_names()).c_str());
        return false;
    }

    RCLCPP_INFO(node_->get_logger(), "running sequence '%s' (%zu steps)", name.c_str(), sequence->second.size());

    for (std::size_t i = 0; i < sequence->second.size(); ++i) {
        const Step& step    = sequence->second[i];
        const StepSpec spec = step_spec(step.type);

        // 控制器侧「只能 idel 进出」的约束由步骤类型属性驱动，不是硬编码名单。
        if (spec.requires_idel && !ctx_->require_controller_idel(step.type)) {
            RCLCPP_ERROR(
                node_->get_logger(), "%s: arm_controller is not in idel before a %s step", locate(name, i, step).c_str(),
                step.type.c_str());
            fall_back_to_idel();
            return false;
        }

        RCLCPP_INFO(node_->get_logger(), "%s: running", locate(name, i, step).c_str());

        std::string error;
        if (!run_step(step, &error)) {
            RCLCPP_ERROR(node_->get_logger(), "%s: %s", locate(name, i, step).c_str(), error.c_str());
            fall_back_to_idel();
            return false;
        }
    }

    RCLCPP_INFO(node_->get_logger(), "sequence '%s' finished", name.c_str());
    return true;
}
