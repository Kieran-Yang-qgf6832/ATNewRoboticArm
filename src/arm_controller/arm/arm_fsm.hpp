#pragma once

// 兼容入口：保留原有 include 传递性，具体状态声明已拆分到独立头文件。
#include "arm_fsm_common.hpp"
#include "hold_gravity_feedforward.hpp"
#include "idel_state.hpp"
#include "reset_state.hpp"
#include "cart_traj_state.hpp"
#include "joint_traj_state.hpp"
#include "servo_state.hpp"
#include "admittance_state.hpp"
#include "teach_pendant_state.hpp"
#include "paramter_measure_state.hpp"
#include "inertial_hold_state.hpp"
