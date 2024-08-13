// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include <algorithm>
#include "state_machine_manager/state_machine_manager.hpp"
#include "glog/logging.h"
#include "base/log_helper.hpp"

namespace qrb
{
namespace arm_manager
{
StateMachineManager& StateMachineManager::get_instance()
{
  static StateMachineManager instance;
  return instance;
}

bool inline StateMachineManager::action_uuid_equal_(const ActionUuid& uuid1,
                                                    const ActionUuid& uuid2)
{
  return std::equal(uuid1.uuid.begin(), uuid1.uuid.end(), uuid2.uuid.begin());
}

bool inline StateMachineManager::do_service_callback_(const ServiceCallback& service_callback)
{
  bool result = false;
  if (service_callback.callback) {
    result = service_callback.callback();
  } else {
    LOG(ERROR) << "callback for service function is nullptr.";
  }
  return result;
}

bool inline StateMachineManager::start_action_(const ActionCallback& action_callback)
{
  bool result = false;
  if (action_callback.callback) {
    this->action_thread_manager_ =
        std::make_shared<ActionThreadManager>(action_callback.action_uuid, false, false);
    std::thread{ action_callback.callback, std::ref(this->action_thread_manager_->thread_stop),
                 std::ref(this->action_thread_manager_->thread_done) }
        .detach();
    result = true;
  } else {
    LOG(ERROR) << "callback for action function is nullptr.";
  }
  return result;
}

bool inline StateMachineManager::stop_action_()
{
  bool result = false;
  if (this->action_thread_manager_) {
    if (this->action_thread_manager_->thread_done == false) {
      this->action_thread_manager_->thread_stop = true;
    } else {
      this->arm_service_state_ = ArmServiceStateMachine::READY;
      this->action_thread_manager_ = nullptr;
    }
    result = true;
  } else {
    LOG(WARNING) << "pointer of action thread manager is nullptr.";
  }
  return result;
}

bool StateMachineManager::handle_state_machine_service_event(
    ArmServiceStateMachineEvent event, const ServiceCallback& service_callback)
{
  bool result = false;
  LOG(INFO) << "received event: " << StringUtil::state_machine_event_to_string(event)
            << " in state: " << StringUtil::state_machine_state_to_string(this->arm_service_state_);
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  switch (event) {
    case ArmServiceStateMachineEvent::SERVICE_ARM_MANUAL_CONTROL:
      if (this->arm_service_state_ == ArmServiceStateMachine::READY ||
          this->arm_service_state_ == ArmServiceStateMachine::ON_OPEN_CONTROL_ACTION) {
        result = this->do_service_callback_(service_callback);
      } else {
        LOG(INFO) << "rejected.";
      }
      break;

    case ArmServiceStateMachineEvent::SERVICE_FILE_CHECK:
      if (this->arm_service_state_ != ArmServiceStateMachine::ERROR) {
        result = this->do_service_callback_(service_callback);
      } else {
        LOG(INFO) << "rejected.";
      }
      break;

    case ArmServiceStateMachineEvent::SERVICE_FILE_CHANGE:
      if (this->arm_service_state_ == ArmServiceStateMachine::READY) {
        result = this->do_service_callback_(service_callback);
      } else {
        LOG(INFO) << "rejected.";
      }
      break;

    default:
      LOG(ERROR) << "invalid state machine event.";
      break;
  }

  return result;
}

bool StateMachineManager::handle_state_machine_action_event(ArmServiceStateMachineEvent event,
                                                            const ActionCallback& action_callback)
{
  bool result = false;
  LOG(INFO) << "received event: " << StringUtil::state_machine_event_to_string(event)
            << " in state: " << StringUtil::state_machine_state_to_string(this->arm_service_state_);
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  switch (event) {
    case ArmServiceStateMachineEvent::ACTION_OPEN_CONTROL_START:
      if (this->arm_service_state_ == ArmServiceStateMachine::READY) {
        result = this->start_action_(action_callback);
        if (result) {
          this->arm_service_state_ = ArmServiceStateMachine::ON_OPEN_CONTROL_ACTION;
        }
      } else {
        LOG(INFO) << "rejected.";
      }
      break;
    case ArmServiceStateMachineEvent::ACTION_CLOSED_CONTROL_START:
      if (this->arm_service_state_ == ArmServiceStateMachine::READY) {
        result = this->start_action_(action_callback);
        if (result) {
          this->arm_service_state_ = ArmServiceStateMachine::ON_CLOSED_CONTROL_ACTION;
        }
      } else {
        LOG(INFO) << "rejected.";
      }
      break;
    case ArmServiceStateMachineEvent::ACTION_STOP:
      if (this->arm_service_state_ == ArmServiceStateMachine::ON_OPEN_CONTROL_ACTION ||
          this->arm_service_state_ == ArmServiceStateMachine::ON_CLOSED_CONTROL_ACTION) {
        if (this->action_uuid_equal_(this->action_thread_manager_->action_uuid,
                                     action_callback.action_uuid)) {
          result = this->stop_action_();
        } else {
          LOG(WARNING) << "action uuids don't match.";
        }
      } else {
        LOG(INFO) << "rejected.";
      }
      break;

    default:
      LOG(ERROR) << "invalid state machine event.";
      break;
  }

  return result;
}

bool StateMachineManager::handle_state_machine_exception_event(ArmServiceStateMachineEvent event)
{
  bool result = false;
  LOG(INFO) << "received event: " << StringUtil::state_machine_event_to_string(event)
            << " in state: " << StringUtil::state_machine_state_to_string(this->arm_service_state_);
  std::lock_guard<std::mutex> lock(this->state_machine_lock_);
  switch (event) {
    case ArmServiceStateMachineEvent::YIELD_START:
      switch (this->arm_service_state_) {
        case ArmServiceStateMachine::ON_OPEN_CONTROL_ACTION:
          // fall through
        case ArmServiceStateMachine::ON_CLOSED_CONTROL_ACTION:
          result = this->stop_action_();
          this->arm_service_state_ = ArmServiceStateMachine::YIELD;
          break;
        case ArmServiceStateMachine::READY:
          this->arm_service_state_ = ArmServiceStateMachine::YIELD;
          result = true;
          break;
        default:
          LOG(INFO) << "rejected.";
          break;
      }
      break;

    case ArmServiceStateMachineEvent::YIELD_STOP:
      if (this->arm_service_state_ == ArmServiceStateMachine::YIELD) {
        this->arm_service_state_ = ArmServiceStateMachine::READY;
        result = true;
      } else {
        LOG(INFO) << "rejected.";
      }
      break;

    case ArmServiceStateMachineEvent::ERROR_IN:
      switch (this->arm_service_state_) {
        case ArmServiceStateMachine::ON_OPEN_CONTROL_ACTION:
          // fall through
        case ArmServiceStateMachine::ON_CLOSED_CONTROL_ACTION:
          result = this->stop_action_();
          this->arm_service_state_ = ArmServiceStateMachine::ERROR;
          // fall through
        case ArmServiceStateMachine::READY:
          // fall through
        case ArmServiceStateMachine::YIELD:
          this->arm_service_state_ = ArmServiceStateMachine::ERROR;
          break;
        default:
          LOG(INFO) << "rejected.";
          break;
      }
      break;

    case ArmServiceStateMachineEvent::ERROR_EXIT:
      if (this->arm_service_state_ == ArmServiceStateMachine::ERROR) {
        this->arm_service_state_ = ArmServiceStateMachine::READY;
        result = true;
      } else {
        LOG(INFO) << "rejected.";
      }
      break;

    default:
      LOG(ERROR) << "invalid state machine event.";
      break;
  }

  return result;
}

}  // namespace arm_manager
}  // namespace qrb