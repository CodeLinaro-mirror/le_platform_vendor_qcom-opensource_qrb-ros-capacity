// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_INTERFACE_HPP_
#define QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_INTERFACE_HPP_

#include <vector>
#include <stdint.h>
#include <functional>
#include <memory>
#include <chrono>

namespace qrb
{
namespace arm_manager
{
constexpr int32_t DEFAULT_MANIPULATOR_ID = 1;

enum class ManipulatorControlMode : int32_t
{
  ERROR = -1,
  OFFLINE = 0,
  CONTROLLING = 1,
  TEACHING = 2
};

struct ManipulatorControlParams
{
  double speed;
  double accleration;
  double time;
  double radius;
};
constexpr ManipulatorControlParams DEFAULT_MANIPULATOR_CONTROL_PARAMS = { 1.0, 1.0, 0, 0 };

struct ManipulatorTcpPose
{
  double position_x;
  double position_y;
  double position_z;
  double orientation_x;
  double orientation_y;
  double orientation_z;
  double orientation_w;
};
struct ManipulatorGetControlMode
{
  int32_t manipulator_id;

  int32_t mode;
};
struct ManipulatorSetControlMode
{
  int32_t manipulator_id;
  int32_t mode;

  bool result;
};
struct ManipulatorGetTcpPose
{
  int32_t manipulator_id;

  bool result;
  ManipulatorTcpPose tcp_pose;
};
struct ManipulatorMoveTcpPose
{
  int32_t manipulator_id;
  ManipulatorControlParams control_params;
  ManipulatorTcpPose tcp_pose;

  bool result;
};
struct ManipulatorGetJointPose
{
  int32_t manipulator_id;

  bool result;
  std::vector<double> joints_pose;
  int32_t joints_num;
};
struct ManipulatorMoveJointPose
{
  int32_t manipulator_id;
  ManipulatorControlParams control_params;
  std::vector<double> joints_pose;
  int32_t joints_num;

  bool result;
};
struct ManipulatorTargetReachable
{
  int32_t manipulator_id;
  ManipulatorTcpPose tcp_pose;

  bool result;
};
struct ManipulatorClawGetStatus
{
  int32_t manipulator_id;

  std::vector<double> force;
  std::vector<double> amplitude;
  bool result;
};
struct ManipulatorClawControl
{
  int32_t manipulator_id;
  std::vector<double> force;
  std::vector<double> amplitude;

  bool result;
};
struct ManipulatorException
{
  int32_t manipulator_id;
  int32_t error_code;
};

struct ManipulatorControlCallback
{
  std::function<bool(ManipulatorGetControlMode&, std::chrono::milliseconds)>
      get_control_mode_callback;
  std::function<bool(ManipulatorSetControlMode&, std::chrono::milliseconds)>
      set_control_mode_callback;
  std::function<bool(ManipulatorGetJointPose&, std::chrono::milliseconds)> get_joint_pose_callback;
  std::function<bool(ManipulatorMoveJointPose&, std::chrono::milliseconds)>
      move_joint_pose_callback;
  std::function<bool(ManipulatorGetTcpPose&, std::chrono::milliseconds)> get_tcp_pose_callback;
  std::function<bool(ManipulatorMoveTcpPose&, std::chrono::milliseconds)> move_tcp_pose_callback;
  std::function<bool(ManipulatorTargetReachable&, std::chrono::milliseconds)>
      check_target_reachable_callback;
  std::function<bool(ManipulatorClawGetStatus&, std::chrono::milliseconds)>
      get_claw_status_callback;
  std::function<bool(ManipulatorClawControl&, std::chrono::milliseconds)> control_claw_callback;
};

class ManipulatorControlManagerBase
{
public:
  virtual bool register_manipulator_control_callback(const ManipulatorControlCallback callback) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_INTERFACE_HPP_