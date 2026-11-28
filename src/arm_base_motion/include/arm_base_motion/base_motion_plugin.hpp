#pragma once

#include <memory>
#include <string>
#include <vector>

#include <geometry_msgs/msg/pose_stamped.hpp>
#include <mujoco/mujoco.h>
#include <rclcpp/rclcpp.hpp>
#include <realtime_tools/realtime_publisher.hpp>
#include <sensor_msgs/msg/joint_state.hpp>

#include <mujoco_ros2_control_plugins/mujoco_ros2_control_plugins_base.hpp>
#include <robot_msgs/contracts.hpp>
#include <robot_msgs/msg/base_motion_state.hpp>

namespace arm_base_motion
{

/**
 * @brief 脚本化基座运动驱动插件（MuJoCo mocap 基座，运动学驱动）
 *
 * 基座 body 在 MJCF 里是 `mocap="true"` 的运动学体，每个物理步之前直接写
 * @c data->mocap_pos / @c mocap_quat，使基座按参数化轨迹运动。
 *
 * 三种轨迹（参数 @c profile）：
 * - @c sine（默认，沿用 inertial_hold 的复合正弦）：
 *     x(τ)   = x0 + Ax·sin(2π·fx·τ + φx)
 *     y(τ)   = Ay·sin(2π·fy·τ + φy)
 *     yaw(τ) = yaw0 + Ayaw·sin(2π·fyaw·τ + φyaw)      τ = max(0, t − start_delay)
 * - @c chirp：单轴恒定位移幅值的线性扫频，x = A·sin(2π(f0·τ + 0.5·k·τ²))，
 *   k = (f1 − f0) / T；扫频结束后停在末位置（速度/加速度为 0）。
 * - @c trapezoid：起停梯形序列，每段沿 x / y / yaw 之一做加速度受限的
 *   加-匀-减速运动，段间停顿 @c trapezoid_pause 秒，整套序列重复
 *   @c trapezoid_repeats 次。加速度在段起点/终点是阶跃，正好激励柔性模态。
 *
 * 为什么用 mocap 而不是 freejoint：
 * - freejoint 的基座仍然有质量，手臂反力会让它产生加速度；把 qpos/qvel 每步「钉回去」
 *   并不能消除这项加速度，手臂会看到一个被放大/反向的重力（实测 joint qacc 与固定基座
 *   差 4 倍以上，控制器开重力前馈后直接发散）；
 * - mocap 体没有自由度、没有加速度，手臂的关节动力学与固定基座模型**逐位一致**
 *   （离线对比：初始 joint qacc 完全相同），控制的物理假设与控制器里的固定基座
 *   Pinocchio 模型正好对齐。
 * 代价是基座速度/加速度只体现在解析轨迹与话题里，不进入 MuJoCo 的科氏/离心项——
 * 本实验的基座速度（<0.3 m/s、<0.25 rad/s）下这一项相对 g 小于 0.3%，可忽略。
 *
 * 同时在 @c update() 里发布：
 * - @c robot_msgs/msg/BaseMotionState（world 系位姿 + 线/角速度 + 线/角加速度）；
 * - @c geometry_msgs/msg/PoseStamped：末端 site 相对基座 body 的真值位姿（frame_id =
 *   基座 body 名）。串联弹性把变形放在电机侧之后，控制器只能看到电机侧关节角，
 *   这条真值话题是验收「末端相对车体是否在摆」的唯一无偏观测。
 *
 * 参数（YAML 段 @c mujoco_plugins.<name>.*）：
 * - @c body / @c topic / @c start_delay
 * - @c profile：sine | chirp | trapezoid
 * - sine：@c x_amplitude / @c x_frequency / @c x_phase / @c y_* / @c yaw_amplitude_deg / @c yaw_*
 * - chirp：@c chirp_axis / @c chirp_start_hz / @c chirp_end_hz / @c chirp_duration /
 *          @c chirp_amplitude（x/y 为米，yaw 为度）
 * - trapezoid：@c trapezoid_segments（字符串数组，元素形如 "x:0.15" / "yaw:15"）、
 *              @c trapezoid_accel（x/y 为 m/s²，yaw 为 rad/s²）、
 *              @c trapezoid_cruise_velocity（x/y 为 m/s，yaw 为 rad/s）、
 *              @c trapezoid_pause、@c trapezoid_repeats
 * - 真值：@c tip_topic / @c tip_site / @c base_body / @c publish_tip
 */
class BaseMotionPlugin : public mujoco_ros2_control_plugins::MuJoCoROS2ControlPluginBase
{
public:
  BaseMotionPlugin() = default;
  ~BaseMotionPlugin() override = default;

  bool init(rclcpp::Node::SharedPtr node, const mjModel* model, mjData* data) override;
  void pre_step(mjData* data) override;
  void update(const mjModel* model, mjData* data) override;
  void cleanup() override;

private:
  /// 轨迹在 τ（秒）处的状态与一、二阶导数
  struct MotionState {
    double x{ 0.0 };
    double y{ 0.0 };
    double yaw{ 0.0 };
    double vx{ 0.0 };
    double vy{ 0.0 };
    double yaw_rate{ 0.0 };
    double ax{ 0.0 };
    double ay{ 0.0 };
    double yaw_accel{ 0.0 };
  };

  enum class Profile {
    kSine,
    kChirp,
    kTrapezoid,
  };

  /// 梯形序列中的一段（加-匀-减速 + 停顿）
  struct Move {
    int axis{ 0 };          ///< 0 = x, 1 = y, 2 = yaw
    double start{ 0.0 };    ///< 本段起始值
    double delta{ 0.0 };    ///< 本段位移（带符号）
    double accel{ 0.0 };    ///< 带符号加速度
    double v_peak{ 0.0 };   ///< 带符号峰值速度
    double t_acc{ 0.0 };    ///< 加/减速时长
    double t_cruise{ 0.0 }; ///< 匀速时长
    double t_total{ 0.0 };  ///< 运动总时长（不含停顿）
    double pause{ 0.0 };    ///< 段后停顿
    double t_begin{ 0.0 };  ///< 本段在 profile 时间轴上的起点
  };

  /// 在 τ（已扣除 start_delay，>= 0）处求值
  MotionState evaluate(double tau) const;

  MotionState evaluate_sine(double tau) const;
  MotionState evaluate_chirp(double tau) const;
  MotionState evaluate_trapezoid(double tau) const;

  /// 把 @c trapezoid_segments 参数展开成一段段的梯形运动
  void build_trapezoid(const std::vector<std::string>& segments);
  void append_move(int axis, double start, double delta, double pause);

  /// 把轨迹状态写进 live mjData 的 mocap 位姿
  void write_state(mjData* data, const MotionState& motion) const;

  /**
   * @brief 把基座加速度的惯性载荷注入机械臂（mocap 基座的必要补偿）
   *
   * mocap 基座没有速度/加速度状态，MuJoCo 只把它当成每步变化的静态位姿；子连杆
   * 因此感受不到 `-m·a_base` 的惯性力，柔性关节不会被激励。这里在每个物理步之前
   * 用解析轨迹的 a_base / ω / α 给每个连杆质心施加等效惯性力 `-m·a_com`：
   *
   *   a_com = a_b + α × r + ω × (ω × r)
   *
   * 注入的广义力 Σ Jᵀ·(-m a_com) 与控制器 base_motion_torque() 算出的 τ_ff 正好
   * 反号——A/B 就是看前馈能不能把这组载荷抵消掉。这是「规定基座加速度」的等效
   * 载荷，不是浮动基座的完整反作用动力学（后者超出本规格）。
   */
  void apply_inertial_loads(mjData* data, const MotionState& motion) const;

  rclcpp::Node::SharedPtr node_;
  rclcpp::Logger logger_{ rclcpp::get_logger("BaseMotionPlugin") };
  const mjModel* model_{ nullptr };

  int mocap_id_{ -1 };  ///< base body 的 mocap 下标（body_mocapid）
  int base_body_id_{ -1 };  ///< 基座 body（真值话题的参考系）
  int tip_site_id_{ -1 };   ///< 末端 site（真值话题的被测点）

  double init_time_{ 0.0 };  ///< init 时刻的仿真时间，作为轨迹时间原点
  double x0_{ 0.0 };         ///< 初始位姿（轨迹的零点）
  double y0_{ 0.0 };
  double z0_{ 0.0 };
  double yaw0_{ 0.0 };

  double start_delay_{ 5.0 };

  Profile profile_{ Profile::kSine };

  // sine 参数
  double x_amplitude_{ 0.0 };
  double x_frequency_{ 0.0 };
  double x_phase_{ 0.0 };
  double y_amplitude_{ 0.0 };
  double y_frequency_{ 0.0 };
  double y_phase_{ 0.0 };
  double yaw_amplitude_{ 0.0 };  ///< 弧度
  double yaw_frequency_{ 0.0 };
  double yaw_phase_{ 0.0 };

  // chirp 参数
  int chirp_axis_{ 0 };            ///< 0 = x, 1 = y, 2 = yaw
  double chirp_start_hz_{ 2.0 };
  double chirp_end_hz_{ 12.0 };
  double chirp_duration_{ 15.0 };
  double chirp_amplitude_{ 0.0005 };  ///< x/y 米；yaw 度（init 时转弧度）
  double chirp_envelope_{ 0.5 };      ///< 首尾半余弦包络时长（秒），保证位移/速度/加速度连续
  MotionState chirp_end_state_;      ///< 扫频结束时的位置，之后保持不变

  // trapezoid 参数
  std::vector<Move> moves_;        ///< 展开后的段序列
  double trapezoid_accel_{ 0.75 };              ///< x/y 加速度 [m/s²]
  double trapezoid_cruise_velocity_{ 0.15 };    ///< x/y 匀速上限 [m/s]
  double trapezoid_yaw_accel_{ 0.5 };           ///< yaw 角加速度 [rad/s²]
  double trapezoid_yaw_cruise_velocity_{ 0.2 }; ///< yaw 角速度上限 [rad/s]
  double trapezoid_pause_{ 3.0 };
  int trapezoid_repeats_{ 1 };

  bool publish_tip_{ true };
  std::string tip_topic_{ "/base_ff_tip_state" };
  std::string tip_site_name_{ "ee_site" };
  std::string base_body_name_{ robot_msgs::contracts::kBaseFrame };

  /// 是否注入基座加速度的等效惯性载荷（柔性场景必须打开，否则柔性关节不会被激励）
  bool inject_inertial_loads_{ false };
  /// 参与注入的 body 下标（质量大于阈值的连杆；mocap 基座与电机侧小质量体不在内）
  std::vector<int> load_body_ids_;

  /// 串联弹性关节（名字以 _elastic 结尾）的位置/速度发布：标定用它分离柔性模态，
  /// 电机侧 joint_states 上看不到这段形变。
  bool publish_elastic_joints_{ true };
  std::string elastic_joint_topic_{ "/base_ff_elastic_joints" };
  std::vector<std::string> elastic_joint_names_;
  std::vector<int> elastic_qpos_adr_;
  std::vector<int> elastic_qvel_adr_;
  std::unique_ptr<realtime_tools::RealtimePublisher<sensor_msgs::msg::JointState>> elastic_publisher_;

  std::unique_ptr<realtime_tools::RealtimePublisher<robot_msgs::msg::BaseMotionState>> publisher_;
  std::unique_ptr<realtime_tools::RealtimePublisher<geometry_msgs::msg::PoseStamped>> tip_publisher_;
};

}  // namespace arm_base_motion
