#ifndef ROBOT_MSGS__CONTRACTS_HPP_
#define ROBOT_MSGS__CONTRACTS_HPP_

// 跨包接口契约：与 share/robot_msgs/contracts.yaml 保持同一组取值。
// 修改前先确认实机、launch 与 rosbag 回放依赖的对外名称不变。
namespace robot_msgs::contracts {

inline constexpr const char* kArmCartTrajTopic          = "arm_cart_traj";
inline constexpr const char* kArmJointTrajTopic         = "arm_joint_traj";
inline constexpr const char* kArmJointTrajTopicAbsolute = "/arm_joint_traj";
inline constexpr const char* kArmServoTopic             = "arm_servo";
inline constexpr const char* kArmServoTopicAbsolute     = "/arm_servo";
inline constexpr const char* kBaseMotionStateTopic      = "base_motion_state";
inline constexpr const char* kBaseMotionStateTopicAbsolute = "/base_motion_state";
inline constexpr const char* kTargetFaceTopic           = "target_face";
inline constexpr const char* kTargetFaceBigTopic        = "target_face_big";
inline constexpr const char* kTargetFaceBigTopTopic     = "target_face_big_top";
inline constexpr const char* kTargetFaceSkyTopic        = "target_face_sky";
inline constexpr const char* kTargetFaceGroundTopic     = "target_face_ground";
inline constexpr const char* kTargetFaceStackTopic      = "target_face_stack";
inline constexpr const char* kDetectionModeService      = "/usb_stereo_detector/set_detection_mode";
inline constexpr const char* kJointStatesTopic          = "/joint_states";

inline constexpr const char* kControllerStateTopicLocal    = "~/state";
inline constexpr const char* kControllerStateTopicAbsolute = "/arm_controller/state";
inline constexpr const char* kCartTrajStatusTopicLocal     = "~/cart_traj_status";
inline constexpr const char* kCartTrajStatusTopicAbsolute  = "/arm_controller/cart_traj_status";

inline constexpr const char* kExpStateParam      = "exp_state";
inline constexpr const char* kControllerNodeName = "arm_controller";
inline constexpr const char* kBaseFrame          = "base_link";

}  // namespace robot_msgs::contracts

#endif  // ROBOT_MSGS__CONTRACTS_HPP_
