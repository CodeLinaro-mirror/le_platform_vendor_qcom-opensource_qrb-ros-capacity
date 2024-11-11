// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_MANUAL_CONTROL_INTERFACE_HPP_
#define QRB_ARM_MANAGER__ARM_MANUAL_CONTROL_INTERFACE_HPP_

#include <memory>
#include "qrb_robot_arm_manager/manipulator_control_manager/manipulator_control_manager_interface.hpp"

namespace qrb
{
namespace arm_manager
{
class ArmManualControlBase
{
public:
  virtual bool get_control_mode(ManipulatorGetControlMode&) = 0;
  virtual bool set_control_mode(ManipulatorSetControlMode&) = 0;
  virtual bool get_tcp_pose(ManipulatorGetTcpPose&) = 0;
  virtual bool move_tcp_pose(ManipulatorMoveTcpPose&) = 0;
  virtual bool get_joint_pose(ManipulatorGetJointPose&) = 0;
  virtual bool move_joint_pose(ManipulatorMoveJointPose&) = 0;
  virtual bool check_target_reachable(ManipulatorTargetReachable&) = 0;
  virtual bool get_claw_status(ManipulatorClawGetStatus&) = 0;
  virtual bool control_claw(ManipulatorClawControl&) = 0;
};
}  // namespace arm_manager
}  // namespace qrb
#endif  // QRB_ARM_MANAGER__ARM_MANUAL_CONTROL_INTERFACE_HPP_