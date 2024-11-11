// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "arm_manual_control/arm_manual_control.hpp"
#include "glog/logging.h"

using namespace std::placeholders;

namespace qrb
{
namespace arm_manager
{
ArmManualControl::ArmManualControl()
{
  ArmManualCtlEvtHandler handler;
  handler.set_control_mode = std::bind(&ArmManualControl::set_control_mode_func_, this, _1);
  handler.move_tcp_pose = std::bind(&ArmManualControl::move_tcp_pose_func_, this, _1);
  handler.move_joint_pose = std::bind(&ArmManualControl::move_joint_pose_func_, this, _1);
  handler.control_claw = std::bind(&ArmManualControl::control_claw_func_, this, _1);
  this->state_machine_instance_.register_arm_manual_control_evt_handler(handler);
}

bool ArmManualControl::set_control_mode_func_(std::any data)
{
  return this->manipulator_control_manager_instance.set_control_mode(
      std::any_cast<std::reference_wrapper<ManipulatorSetControlMode>>(data));
}

bool ArmManualControl::move_tcp_pose_func_(std::any data)
{
  return this->manipulator_control_manager_instance.move_tcp_pose(
      std::any_cast<std::reference_wrapper<ManipulatorMoveTcpPose>>(data));
}

bool ArmManualControl::move_joint_pose_func_(std::any data)
{
  return this->manipulator_control_manager_instance.move_joint_pose(
      std::any_cast<std::reference_wrapper<ManipulatorMoveJointPose>>(data));
}

bool ArmManualControl::control_claw_func_(std::any data)
{
  return this->manipulator_control_manager_instance.control_claw(
      std::any_cast<std::reference_wrapper<ManipulatorClawControl>>(data));
}

bool ArmManualControl::get_control_mode(ManipulatorGetControlMode& data)
{
  return this->manipulator_control_manager_instance.get_control_mode(data);
}

bool ArmManualControl::set_control_mode(ManipulatorSetControlMode& data)
{
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_SET_CTL_MODE,
                                                    std::ref(data));
}

bool ArmManualControl::get_tcp_pose(ManipulatorGetTcpPose& data)
{
  return this->manipulator_control_manager_instance.get_tcp_pose(data);
}

bool ArmManualControl::move_tcp_pose(ManipulatorMoveTcpPose& data)
{
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_MOVE_TCP_POSE,
                                                    std::ref(data));
}

bool ArmManualControl::get_joint_pose(ManipulatorGetJointPose& data)
{
  return this->manipulator_control_manager_instance.get_joint_pose(data);
}

bool ArmManualControl::move_joint_pose(ManipulatorMoveJointPose& data)
{
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_MOVE_JOINT_POSE,
                                                    std::ref(data));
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
  return this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_CONTROL_CLAW,
                                                    std::ref(data));
}
}  // namespace arm_manager
}  // namespace qrb