// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "system_status_monitor/system_status_monitor.hpp"
#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
bool SystemStatusMonitor::handle_amr_status(int state)
{
  bool result = false;
  switch (state) {
    case static_cast<int>(AmrStatus::INACTIVE):
      // fall through
    case static_cast<int>(AmrStatus::IDLE):
      // fall through
    case static_cast<int>(AmrStatus::ON_ERROR):
      result = this->state_machine_instance.handle_state_machine_exception_event(
          ArmServiceStateMachineEvent::YIELD_STOP);
      break;

    case static_cast<int>(AmrStatus::READY):
      // fall through
    case static_cast<int>(AmrStatus::ON_AE):
      // fall through
    case static_cast<int>(AmrStatus::ON_P2P_NAV):
      // fall through
    case static_cast<int>(AmrStatus::P2P_NAV_WAIT):
      // fall through
    case static_cast<int>(AmrStatus::ON_FOLLOWPATH):
      // fall through
    case static_cast<int>(AmrStatus::FOLLOWPATH_WAIT):
      // fall through
    case static_cast<int>(AmrStatus::ON_RETURN_CHARGING):
      result = this->state_machine_instance.handle_state_machine_exception_event(
          ArmServiceStateMachineEvent::YIELD_START);
      break;

    default:
      LOG(ERROR) << "invalid state.";
      break;
  }

  return result;
}

bool SystemStatusMonitor::handle_manipulator_exception(ManipulatorException exception)
{
  bool result = false;
  if (exception.manipulator_id == DEFAULT_MANIPULATOR_ID) {
    LOG(INFO) << "manipulator error code: " << exception.error_code;
    this->manipulator_control_manager_instance_.handle_manipulator_error();
    result = this->state_machine_instance.handle_state_machine_exception_event(
        ArmServiceStateMachineEvent::ERROR_IN);
  } else {
    LOG(ERROR) << "invalid manipulator id.";
  }

  return result;
}

}  // namespace arm_manager
}  // namespace qrb