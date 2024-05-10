/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_LOW_POWER_MANAGER
#define AMR_CONTROLLER_LOW_POWER_MANAGER

#include "amr_state_machine.h"
#include "amr_mode_service_client.h"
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
  IDLE           = 3,  // charging module is idle state
  SEARCHING      = 5,  // charging module is searching the infrared
  CONTROLLING    = 6,  // charging module is controlling the robot
  FORCE_CHARGING = 7,  // charging can not be interrupted
  CHARGING       = 1,
  CHARGING_DONE  = 4,  // completed charging
  ERROR          = 8,
};

enum class SetControlMode
{
  APPLICATION        = 0,
  CHARGER            = 1,
  REMOTE_CONTROLLER  = 2,
};

class LowPowerManager
{
private:
  std::shared_ptr<AMRStateMachine> state_machine_;
  std::shared_ptr<AMRModeServiceClient> amr_mode_client_;
  void send_event(const int event);
  void set_charger_mode();
  void set_navigation_mode();

  float current_battery_voltage_level_;
  uint8_t charging_station_;
  rclcpp::Logger logger_{ rclcpp::get_logger("low_power_manager") };

public:
  void notify_battery_changed(float battery_vol);
  void notify_charging_state_changed(uint8_t state);
  LowPowerManager(std::shared_ptr<AMRStateMachine>& state_machine,
                  std::shared_ptr<AMRModeServiceClient>& client);
  ~LowPowerManager();
};
}
#endif