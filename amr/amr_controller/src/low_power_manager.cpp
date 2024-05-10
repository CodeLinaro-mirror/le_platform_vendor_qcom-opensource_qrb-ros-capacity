/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#include "low_power_manager.h"
#include "amr_state_machine.h"

#define LOW_POWER_VOLTAGE_LEVEL 22

namespace amr_controller{

LowPowerManager::LowPowerManager(std::shared_ptr<AMRStateMachine>& state_machine,
                                 std::shared_ptr<AMRModeServiceClient>& client)
: state_machine_(state_machine), amr_mode_client_(client)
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
  switch(state) {
    case (uint8_t)ChargerState::IDLE:
      RCLCPP_INFO(logger_, "Charger idle");
      set_navigation_mode();
      break;
    case (uint8_t)ChargerState::SEARCHING:
      RCLCPP_INFO(logger_, "Searching...");
      break;
    case (uint8_t)ChargerState::CONTROLLING:
      RCLCPP_INFO(logger_, "Controlling...");
      set_charger_mode();
      break;
    case (uint8_t)ChargerState::FORCE_CHARGING:
      RCLCPP_INFO(logger_, "Attached charger pie");
      send_event(Message::RETURN_CHARGING_FINISH);
      break;
    case (uint8_t)ChargerState::CHARGING:
      RCLCPP_INFO(logger_, "Charging...");
      send_event(Message::NORMAL_POWER);
      break;
    case (uint8_t)ChargerState::CHARGING_DONE:
      RCLCPP_INFO(logger_, "Charging done");
      set_navigation_mode();
      break;
    case (uint8_t)ChargerState::ERROR:
      RCLCPP_ERROR(logger_, "Charging station is error");
      set_navigation_mode();
      break;
    default:
      break;
  }
}

void LowPowerManager::send_event(const int event)
{
  state_machine_->process_event(event);
}

void LowPowerManager::set_charger_mode()
{
  amr_mode_client_->change_mode((uint8_t)SetControlMode::CHARGER);
}

void LowPowerManager::set_navigation_mode()
{
  amr_mode_client_->change_mode((uint8_t)SetControlMode::APPLICATION);
}
}