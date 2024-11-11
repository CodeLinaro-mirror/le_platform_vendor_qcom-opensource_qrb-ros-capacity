// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "state_machine_manager/state_machine_manager.hpp"

#include <assert.h>

#include <algorithm>

#include "glog/logging.h"
#include "utils/log_helper.hpp"

using namespace std::placeholders;

namespace qrb
{
namespace arm_manager
{

StateMachineManager::StateMachineManager()
{
  this->stop_action_handler_ = std::bind(&StateMachineManager::stop_all_action_, this, _1);
  // state machine transition table
  this->sm_trans_table_ = { // --- ST_READY ---
    // arm manual control
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_SET_CTL_MODE },
        { ArmManagerSmState::ST_READY, &arm_manual_ctl_evt_handler_.set_control_mode } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_MOVE_TCP_POSE },
        { ArmManagerSmState::ST_READY, &arm_manual_ctl_evt_handler_.move_tcp_pose } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_MOVE_JOINT_POSE },
        { ArmManagerSmState::ST_READY, &arm_manual_ctl_evt_handler_.move_joint_pose } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_CONTROL_CLAW },
        { ArmManagerSmState::ST_READY, &arm_manual_ctl_evt_handler_.control_claw } },
    // arm record and playback
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_START_ARM_CTL_RECORD },
        { ArmManagerSmState::ST_OPEN_CTL_ACTION,
            &arm_record_playback_evt_handler_.start_arm_record } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_START_ARM_TEACH_RECORD },
        { ArmManagerSmState::ST_CLOSED_CTL_ACTION,
            &arm_record_playback_evt_handler_.start_arm_record } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_START_ARM_PLAYBACK },
        { ArmManagerSmState::ST_CLOSED_CTL_ACTION,
            &arm_record_playback_evt_handler_.start_arm_playback } },
    // pose compensation
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_SAVE_POSE_FILE },
        { ArmManagerSmState::ST_READY, &pose_compensation_evt_handler_.save_pose_file } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_START_POSE_COMPENSATION },
        { ArmManagerSmState::ST_CLOSED_CTL_ACTION,
            &pose_compensation_evt_handler_.start_pose_compensation } },
    // exception
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_YIELD_START },
        { ArmManagerSmState::ST_YIELD, nullptr } },
    { { ArmManagerSmState::ST_READY, ArmManagerSmEvt::EV_ERROR_IN },
        { ArmManagerSmState::ST_ERROR, nullptr } },

    // --- ST_OPEN_CTL_ACTION ---
    // arm manual control
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_SET_CTL_MODE },
        { ArmManagerSmState::ST_OPEN_CTL_ACTION, &arm_manual_ctl_evt_handler_.set_control_mode } },
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_MOVE_TCP_POSE },
        { ArmManagerSmState::ST_OPEN_CTL_ACTION, &arm_manual_ctl_evt_handler_.move_tcp_pose } },
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_MOVE_JOINT_POSE },
        { ArmManagerSmState::ST_OPEN_CTL_ACTION, &arm_manual_ctl_evt_handler_.move_joint_pose } },
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_CONTROL_CLAW },
        { ArmManagerSmState::ST_OPEN_CTL_ACTION, &arm_manual_ctl_evt_handler_.control_claw } },
    // action end
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_ACTION_END },
        { ArmManagerSmState::ST_READY, nullptr } },
    // exception
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_YIELD_START },
        { ArmManagerSmState::ST_YIELD, &(this->stop_action_handler_) } },
    { { ArmManagerSmState::ST_OPEN_CTL_ACTION, ArmManagerSmEvt::EV_ERROR_IN },
        { ArmManagerSmState::ST_ERROR, &(this->stop_action_handler_) } },

    // --- ST_CLOSED_CTL_ACTION ---
    // action end
    { { ArmManagerSmState::ST_CLOSED_CTL_ACTION, ArmManagerSmEvt::EV_ACTION_END },
        { ArmManagerSmState::ST_READY, nullptr } },
    // exception
    { { ArmManagerSmState::ST_CLOSED_CTL_ACTION, ArmManagerSmEvt::EV_YIELD_START },
        { ArmManagerSmState::ST_YIELD, &(this->stop_action_handler_) } },
    { { ArmManagerSmState::ST_CLOSED_CTL_ACTION, ArmManagerSmEvt::EV_ERROR_IN },
        { ArmManagerSmState::ST_ERROR, &(this->stop_action_handler_) } },

    // --- ST_YIELD ---
    { { ArmManagerSmState::ST_YIELD, ArmManagerSmEvt::EV_YIELD_STOP },
        { ArmManagerSmState::ST_READY, nullptr } },
    { { ArmManagerSmState::ST_YIELD, ArmManagerSmEvt::EV_ERROR_IN },
        { ArmManagerSmState::ST_ERROR, nullptr } }
  };
}

StateMachineManager & StateMachineManager::get_instance()
{
  static StateMachineManager instance;
  return instance;
}

void StateMachineManager::register_arm_manual_control_evt_handler(
    const ArmManualCtlEvtHandler & handler)
{
  assert(handler.set_control_mode != nullptr);
  assert(handler.move_tcp_pose != nullptr);
  assert(handler.move_joint_pose != nullptr);
  assert(handler.control_claw != nullptr);

  this->arm_manual_ctl_evt_handler_ = handler;
}

void StateMachineManager::register_arm_record_playback_evt_handler(
    const ArmRecordPlaybackEvtHandler & handler)
{
  assert(handler.start_arm_record != nullptr);
  assert(handler.start_arm_playback != nullptr);
  assert(handler.stop_record_playback != nullptr);

  this->arm_record_playback_evt_handler_ = handler;
}

void StateMachineManager::register_pose_compensation_evt_handler(
    const PoseCompensationEvtHandler & handler)
{
  assert(handler.save_pose_file != nullptr);
  assert(handler.start_pose_compensation != nullptr);
  assert(handler.stop_pose_compensation != nullptr);

  this->pose_compensation_evt_handler_ = handler;
}

bool StateMachineManager::stop_all_action_(std::any)
{
  this->arm_record_playback_evt_handler_.stop_record_playback();
  this->pose_compensation_evt_handler_.stop_pose_compensation();
  return true;
}

bool StateMachineManager::handle_event(ArmManagerSmEvt event, std::any data)
{
  bool result = false;
  LOG(INFO) << "received event: " << StringUtil::state_machine_event_to_string(event)
            << " in state: " << StringUtil::state_machine_state_to_string(this->arm_manager_state_);
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  auto it = this->sm_trans_table_.find({ this->arm_manager_state_, event });
  if (it != this->sm_trans_table_.end()) {
    if ((it->second.action == nullptr) || (*it->second.action)(data)) {
      this->arm_manager_state_ = it->second.next_state;
      result = true;
    }
  } else {
    LOG(INFO) << "rejected.";
  }
  LOG(INFO) << "Current state of arm manager state machine: "
            << StringUtil::state_machine_state_to_string(this->arm_manager_state_);
  return result;
}

}  // namespace arm_manager
}  // namespace qrb
