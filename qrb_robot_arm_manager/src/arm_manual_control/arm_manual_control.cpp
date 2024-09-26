// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_manual_control/arm_manual_control.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
ArmManualControl::ArmManualControl()
{
  this->set_control_mode_callback_ = std::bind(&ArmManualControl::set_control_mode_func_, this);
  this->move_tcp_pose_callback_ = std::bind(&ArmManualControl::move_tcp_pose_func_, this);
  this->move_joint_pose_callback_ = std::bind(&ArmManualControl::move_joint_pose_func_, this);
  this->control_claw_callback_ = std::bind(&ArmManualControl::control_claw_func_, this);
}

bool ArmManualControl::set_control_mode_func_()
{
  return this->manipulator_control_manager_instance.set_control_mode(
      *(this->set_control_mode_data_));
}

bool ArmManualControl::move_tcp_pose_func_()
{
  return this->manipulator_control_manager_instance.move_tcp_pose(*(this->move_tcp_pose_data_));
}

bool ArmManualControl::move_joint_pose_func_()
{
  return this->manipulator_control_manager_instance.move_joint_pose(*(this->move_joint_pose_data_));
}

bool ArmManualControl::control_claw_func_()
{
  return this->manipulator_control_manager_instance.control_claw(*(this->control_claw_data_));
}

bool ArmManualControl::get_control_mode(ManipulatorGetControlMode& data)
{
  return this->manipulator_control_manager_instance.get_control_mode(data);
}

bool ArmManualControl::set_control_mode(ManipulatorSetControlMode& data)
{
  this->set_control_mode_data_ = &data;
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_ARM_MANUAL_CONTROL,
      ServiceCallback({ this->set_control_mode_callback_ }));
}

bool ArmManualControl::get_tcp_pose(ManipulatorGetTcpPose& data)
{
  return this->manipulator_control_manager_instance.get_tcp_pose(data);
}

bool ArmManualControl::move_tcp_pose(ManipulatorMoveTcpPose& data)
{
  this->move_tcp_pose_data_ = &data;
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_ARM_MANUAL_CONTROL,
      ServiceCallback({ this->move_tcp_pose_callback_ }));
}

bool ArmManualControl::get_joint_pose(ManipulatorGetJointPose& data)
{
  return this->manipulator_control_manager_instance.get_joint_pose(data);
}

bool ArmManualControl::move_joint_pose(ManipulatorMoveJointPose& data)
{
  this->move_joint_pose_data_ = &data;
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_ARM_MANUAL_CONTROL,
      ServiceCallback({ this->move_joint_pose_callback_ }));
}

bool ArmManualControl::check_target_reachable(ManipulatorTargetReachable& data)
{
  return this->manipulator_control_manager_instance.check_target_reachable(data);
}

bool ArmManualControl::get_claw_status(ManipulatorClawGetStatus& data)
{
  return this->manipulator_control_manager_instance.get_claw_status(data);
}

bool ArmManualControl::control_claw(ManipulatorClawControl& data)
{
  this->control_claw_data_ = &data;
  return this->state_machine_instance.handle_state_machine_service_event(
      ArmServiceStateMachineEvent::SERVICE_ARM_MANUAL_CONTROL,
      ServiceCallback({ this->control_claw_callback_ }));
}
}  // namespace arm_manager
}  // namespace qrb