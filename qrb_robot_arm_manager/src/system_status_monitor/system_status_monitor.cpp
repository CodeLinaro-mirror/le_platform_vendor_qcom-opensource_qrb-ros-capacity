// Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
// SPDX-License-Identifier: BSD-3-Clause-Clear

#include "system_status_monitor/system_status_monitor.hpp"

#include "glog/logging.h"

namespace qrb
{
namespace arm_manager
{
bool SystemStatusMonitor::handle_amr_status(int amr_status)
{
  bool result = false;
  switch (amr_status) {
    case static_cast<int>(AmrStatus::IN_ACTIVE):
      // fall through
    case static_cast<int>(AmrStatus::IDLE):
      // fall through
    case static_cast<int>(AmrStatus::READY):
      // fall through
    case static_cast<int>(AmrStatus::ON_ERROR):
      result = this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_YIELD_STOP, nullptr);
      break;

    case static_cast<int>(AmrStatus::ON_AE):
      // fall through
    case static_cast<int>(AmrStatus::ON_FOLLOW_PATH):
      // fall through
    case static_cast<int>(AmrStatus::FOLLOW_PATH_WAIT):
      // fall through
    case static_cast<int>(AmrStatus::ON_P2PNAV):
      // fall through
    case static_cast<int>(AmrStatus::P2PNAV_WAIT):
      // fall through
    case static_cast<int>(AmrStatus::ON_RETURN_CHARGING):
      // fall through
    case static_cast<int>(AmrStatus::LOW_POWER_CHARGING):
      // fall through
    case static_cast<int>(AmrStatus::ON_ME):
      // fall through
    case static_cast<int>(AmrStatus::ME_DONE):
      // fall through
    case static_cast<int>(AmrStatus::LOCALIZATION):
      result = this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_YIELD_START, nullptr);
      break;

    default:
      // LOG(ERROR) << "invalid state.";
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
    result = this->state_machine_instance_.handle_event(ArmManagerSmEvt::EV_ERROR_IN, nullptr);
  } else {
    LOG(ERROR) << "invalid manipulator id.";
  }

  return result;
}

}  // namespace arm_manager
}  // namespace qrb
