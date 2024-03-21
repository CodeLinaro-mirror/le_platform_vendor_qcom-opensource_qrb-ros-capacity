/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_LOW_POWER_MANAGER
#define AMR_CONTROLLER_LOW_POWER_MANAGER

#include "amr_state_machine.h"
#include <memory>

namespace amr_controller{

enum class ChargeCmd
{
  START = 0, // start charging
  END = 1,   // end charging
};

enum class ChargerState
{
  UNKNOWN        = 0,
  CHARGING       = 1,
  DISCHARGING    = 2,  // charging module is idle state
  NOT_CHARGING   = 3,
  FULL           = 4,  // completed charging
  SEARCHING      = 5,  // charging module is searching the infrared
  CONTROLLING    = 6,  // charging module is controlling the robot
  FORCE_CHARGING = 7,  // charging can not be interrupted
  ERROR          = 8,
};

class LowPowerManager
{
private:
  std::shared_ptr<AMRStateMachine> state_machine_;
  void send_event(const int event);
  float current_battery_voltage_level_;
  uint8_t charging_station_;
  rclcpp::Logger logger_{ rclcpp::get_logger("low_power_manager") };

public:
  void notify_battery_changed(float battery_vol);
  void notify_charging_state_changed(uint8_t state);
  LowPowerManager(std::shared_ptr<AMRStateMachine> & state_machine);
  ~LowPowerManager();
};
}
#endif