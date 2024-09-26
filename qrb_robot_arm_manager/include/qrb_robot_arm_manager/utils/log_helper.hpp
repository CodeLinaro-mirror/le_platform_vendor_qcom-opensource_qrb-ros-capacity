// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#ifndef QRB_ARM_MANAGER__LOG_HELPER_HPP_
#define QRB_ARM_MANAGER__LOG_HELPER_HPP_

#include "state_machine_manager/state_machine_manager.hpp"
#include "manipulator_control_manager/manipulator_control_manager.hpp"
#include "pose_compensation/pose_compensation_executor.hpp"

namespace qrb
{
namespace arm_manager
{
class StringUtil
{
public:
  static std::string state_machine_state_to_string(StateMachineManager::ArmServiceStateMachine type)
  {
    std::string message;
    switch (type) {
      case StateMachineManager::ArmServiceStateMachine::READY:
        message = "READY";
        break;
      case StateMachineManager::ArmServiceStateMachine::ON_OPEN_CONTROL_ACTION:
        message = "ON_OPEN_CONTROL_ACTION";
        break;
      case StateMachineManager::ArmServiceStateMachine::ON_CLOSED_CONTROL_ACTION:
        message = "ON_CLOSED_CONTROL_ACTION";
        break;
      case StateMachineManager::ArmServiceStateMachine::YIELD:
        message = "YIELD";
        break;
      case StateMachineManager::ArmServiceStateMachine::ERROR:
        message = "ERROR";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string state_machine_event_to_string(ArmServiceStateMachineEvent type)
  {
    std::string message;
    switch (type) {
      case ArmServiceStateMachineEvent::SERVICE_ARM_MANUAL_CONTROL:
        message = "SERVICE_ARM_MANUAL_CONTROL";
        break;
      case ArmServiceStateMachineEvent::SERVICE_FILE_CHECK:
        message = "SERVICE_FILE_CHECK";
        break;
      case ArmServiceStateMachineEvent::SERVICE_FILE_CHANGE:
        message = "SERVICE_FILE_CHANGE";
        break;
      case ArmServiceStateMachineEvent::ACTION_OPEN_CONTROL_START:
        message = "ACTION_OPEN_CONTROL_START";
        break;
      case ArmServiceStateMachineEvent::ACTION_CLOSED_CONTROL_START:
        message = "ACTION_CLOSED_CONTROL_START";
        break;
      case ArmServiceStateMachineEvent::ACTION_STOP:
        message = "ACTION_STOP";
        break;
      case ArmServiceStateMachineEvent::YIELD_START:
        message = "YIELD_START";
        break;
      case ArmServiceStateMachineEvent::YIELD_STOP:
        message = "YIELD_STOP";
        break;
      case ArmServiceStateMachineEvent::ERROR_IN:
        message = "ERROR_IN";
        break;
      case ArmServiceStateMachineEvent::ERROR_EXIT:
        message = "ERROR_EXIT";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string manipulator_control_mode_to_string(ManipulatorControlMode type)
  {
    std::string message;
    switch (type) {
      case ManipulatorControlMode::OFFLINE:
        message = "OFFLINE";
        break;
      case ManipulatorControlMode::CONTROLLING:
        message = "CONTROLLING";
        break;
      case ManipulatorControlMode::TEACHING:
        message = "TEACHING";
        break;
      case ManipulatorControlMode::ERROR:
        message = "ERROR";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string pose_compensation_state_to_string(PoseCompensationState type)
  {
    std::string message;
    switch (type) {
      case PoseCompensationState::STARTING:
        message = "STARTING";
        break;
      case PoseCompensationState::AMR_ANGLE_ADJUSTING:
        message = "AMR_ANGLE_ADJUSTING";
        break;
      case PoseCompensationState::AMR_POSITION_ADJUSTING:
        message = "AMR_POSITION_ADJUSTING";
        break;
      case PoseCompensationState::ARM_POSE_ADJUSTING:
        message = "ARM_POSE_ADJUSTING";
        break;
      case PoseCompensationState::DONE:
        message = "DONE";
        break;
      case PoseCompensationState::UNREACHABLE:
        message = "UNREACHABLE";
        break;
      case PoseCompensationState::ERROR:
        message = "ERROR";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }
};
}  // namespace arm_manager
}  // namespace qrb

#endif  // QRB_ARM_MANAGER__LOG_HELPER_HPP_