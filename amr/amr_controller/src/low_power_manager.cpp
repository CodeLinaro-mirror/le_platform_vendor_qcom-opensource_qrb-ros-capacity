/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "low_power_manager.h"
#include "amr_state_machine.h"

#define LOW_POWER_VOLTAGE_LEVEL 20

namespace amr_controller{

LowPowerManager::LowPowerManager(std::shared_ptr<AMRStateMachine> & state_machine)
: state_machine_(state_machine)
{
}

LowPowerManager::~LowPowerManager()
{
}

void LowPowerManager::notify_battery_changed(float battery_vol)
{
  if (battery_vol <= LOW_POWER_VOLTAGE_LEVEL) {
    send_event(Message::LOW_POWER);
  }
  current_battery_voltage_level_ = battery_vol;
}

void LowPowerManager::notify_charging_state_changed(uint8_t state)
{
  charging_station_ = state;
  switch((ChargerState)state) {
    case ChargerState::SEARCHING:
    case ChargerState::CONTROLLING:
    case ChargerState::FORCE_CHARGING:
      send_event(Message::RETURN_CHARGING_FINISH);
      break;
    case ChargerState::CHARGING:
      send_event(Message::NORMAL_POWER);
      break;
    case ChargerState::ERROR:
      RCLCPP_ERROR(logger_, "Charging station is error");
      break;
    default:
      break;
  }
}

void LowPowerManager::send_event(const int event)
{
  state_machine_->process_event(event);
}
}