/*
 * Copyright (c) 2024 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "low_power_manager.hpp"
#include "amr_state_machine.hpp"

#define LOW_POWER_VOLTAGE_LEVEL 22

namespace qrb
{
namespace amr_manager
{

LowPowerManager::LowPowerManager(std::shared_ptr<AMRStateMachine>& state_machine
                                 )
: state_machine_(state_machine)
{
}

LowPowerManager::~LowPowerManager()
{
}

void LowPowerManager::register_change_mode_callback(change_mode_func_t cb)
{
  RCLCPP_INFO(logger_, "register_change_mode_callback");
}

void LowPowerManager::notify_amr_state_changed(int state)
{

}

void LowPowerManager::notify_battery_changed(float battery_vol)
{

}

void LowPowerManager::notify_charging_state_changed(uint8_t state)
{

}

void LowPowerManager::send_event(const int event)
{
}

void LowPowerManager::set_charger_mode()
{

}

void LowPowerManager::set_navigation_mode()
{
}

int LowPowerManager::get_amr_state()
{
  std::unique_lock<std::mutex>lck(*mtx_);
  return amr_state_;
}
}  // namespace amr_manager
}  // namespace qrb