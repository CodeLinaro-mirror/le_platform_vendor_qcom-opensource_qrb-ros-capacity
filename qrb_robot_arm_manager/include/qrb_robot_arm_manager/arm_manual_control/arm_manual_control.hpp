// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__ARM_MANUAL_CONTROL_HPP_
#define QRB_ARM_MANAGER__ARM_MANUAL_CONTROL_HPP_

#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "qrb_arm_manager/arm_manual_control/arm_manual_control_interface.hpp"

namespace qrb
{
namespace arm_manager
{

class ArmManualControl : public ArmManualControlBase
{
private:
  StateMachineManager& state_machine_instance{ StateMachineManager::get_instance() };
  ManipulatorControlManager& manipulator_control_manager_instance{
    ManipulatorControlManager::get_instance()
  };

  ManipulatorSetControlMode* set_control_mode_data_;
  ManipulatorMoveTcpPose* move_tcp_pose_data_;
  ManipulatorMoveJointPose* move_joint_pose_data_;
  ManipulatorClawControl* control_claw_data_;

  bool set_control_mode_func_();
  bool move_tcp_pose_func_();
  bool move_joint_pose_func_();
  bool control_claw_func_();

  std::function<bool()> set_control_mode_callback_;
  std::function<bool()> move_tcp_pose_callback_;
  std::function<bool()> move_joint_pose_callback_;
  std::function<bool()> control_claw_callback_;

public:
  ArmManualControl();
  bool get_control_mode(ManipulatorGetControlMode&);
  bool set_control_mode(ManipulatorSetControlMode&);
  bool get_tcp_pose(ManipulatorGetTcpPose&);
  bool move_tcp_pose(ManipulatorMoveTcpPose&);
  bool get_joint_pose(ManipulatorGetJointPose&);
  bool move_joint_pose(ManipulatorMoveJointPose&);
  bool check_target_reachable(ManipulatorTargetReachable&);
  bool get_claw_status(ManipulatorClawGetStatus&);
  bool control_claw(ManipulatorClawControl&);
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__ARM_MANUAL_CONTROL_HPP_