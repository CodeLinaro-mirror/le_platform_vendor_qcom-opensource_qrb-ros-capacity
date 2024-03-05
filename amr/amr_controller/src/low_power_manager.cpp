/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "low_power_manager.h"
#include "amr_state_machine.h"

#define LOW_POWER_LEVEL 20
#define NORMAL_POWER_LEVEL 80

namespace amr_controller{

LowPowerManager::LowPowerManager(std::shared_ptr<AMRStateMachine> & state_machine)
: state_machine_(state_machine)
{
}

LowPowerManager::~LowPowerManager()
{

}

void LowPowerManager::check_low_power()
{

}

void LowPowerManager::send_low_power_event()
{
  state_machine_->process_event(Message::LOW_POWER);
}

void LowPowerManager::notify_battery_changed(int level)
{
  if (level <= LOW_POWER_LEVEL) {
    send_low_power_event();
  } else if(level >= NORMAL_POWER_LEVEL) {
    state_machine_->process_event(Message::NORMAL_POWER);
  }
  current_battery_level_ = level;
}

void LowPowerManager::notify_receive_infrared_signal()
{
  state_machine_->process_event(Message::RETURN_CHARGING_FINISH);
}

}