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
  static std::string state_machine_state_to_string(StateMachineManager::ArmManagerSmState type)
  {
    std::string message;
    switch (type) {
      case StateMachineManager::ArmManagerSmState::ST_READY:
        message = "ST_READY";
        break;
      case StateMachineManager::ArmManagerSmState::ST_OPEN_CTL_ACTION:
        message = "ST_OPEN_CTL_ACTION";
        break;
      case StateMachineManager::ArmManagerSmState::ST_CLOSED_CTL_ACTION:
        message = "ST_CLOSED_CTL_ACTION";
        break;
      case StateMachineManager::ArmManagerSmState::ST_YIELD:
        message = "ST_YIELD";
        break;
      case StateMachineManager::ArmManagerSmState::ST_ERROR:
        message = "ST_ERROR";
        break;
      default:
        message = "INVAILD";
        break;
    }
    return message;
  }

  static std::string state_machine_event_to_string(ArmManagerSmEvt type)
  {
    std::string message;
    switch (type) {
      case ArmManagerSmEvt::EV_SET_CTL_MODE:
        message = "EV_SET_CTL_MODE";
        break;
      case ArmManagerSmEvt::EV_MOVE_TCP_POSE:
        message = "EV_MOVE_TCP_POSE";
        break;
      case ArmManagerSmEvt::EV_MOVE_JOINT_POSE:
        message = "EV_MOVE_JOINT_POSE";
        break;
      case ArmManagerSmEvt::EV_CONTROL_CLAW:
        message = "EV_CONTROL_CLAW";
        break;
      case ArmManagerSmEvt::EV_START_ARM_CTL_RECORD:
        message = "EV_START_ARM_CTL_RECORD";
        break;
      case ArmManagerSmEvt::EV_START_ARM_TEACH_RECORD:
        message = "EV_START_ARM_TEACH_RECORD";
        break;
      case ArmManagerSmEvt::EV_START_ARM_PLAYBACK:
        message = "EV_START_ARM_PLAYBACK";
        break;
      case ArmManagerSmEvt::EV_SAVE_POSE_FILE:
        message = "EV_SAVE_POSE_FILE";
        break;
      case ArmManagerSmEvt::EV_START_POSE_COMPENSATION:
        message = "EV_START_POSE_COMPENSATION";
        break;
      case ArmManagerSmEvt::EV_ACTION_END:
        message = "EV_ACTION_END";
        break;
      case ArmManagerSmEvt::EV_YIELD_START:
        message = "EV_YIELD_START";
        break;
      case ArmManagerSmEvt::EV_YIELD_STOP:
        message = "EV_YIELD_STOP";
        break;
      case ArmManagerSmEvt::EV_ERROR_IN:
        message = "EV_ERROR_IN";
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