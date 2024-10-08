// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_DATA_TYPE_HPP_
#define QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_DATA_TYPE_HPP_

#include <vector>
#include <stdint.h>
#include <functional>
#include <memory>

namespace qrb
{
namespace arm_manager
{
#define DEFAULT_MANIPULATOR_ID (1)
#define DEFAULT_MANIPULATOR_CONTROL_PARAMS                                                         \
  {                                                                                                \
    1.0, 1.0, 0, 0                                                                                 \
  }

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
  std::function<bool(ManipulatorGetControlMode&)> get_control_mode_callback;
  std::function<bool(ManipulatorSetControlMode&)> set_control_mode_callback;
  std::function<bool(ManipulatorGetJointPose&)> get_joint_pose_callback;
  std::function<bool(ManipulatorMoveJointPose&)> move_joint_pose_callback;
  std::function<bool(ManipulatorGetTcpPose&)> get_tcp_pose_callback;
  std::function<bool(ManipulatorMoveTcpPose&)> move_tcp_pose_callback;
  std::function<bool(ManipulatorTargetReachable&)> check_target_reachable_callback;
  std::function<bool(ManipulatorClawGetStatus&)> get_claw_status_callback;
  std::function<bool(ManipulatorClawControl&)> control_claw_callback;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__MANIPULATOR_CONTROL_MANAGER_DATA_TYPE_HPP_