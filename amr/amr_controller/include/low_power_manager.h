/*
 * Copyright (c) 2023 Qualcomm Innovation Center, Inc. All rights reserved.
 * SPDX-License-Identifier: BSD-3-Clause-Clear
 */

#ifndef AMR_CONTROLLER_LOW_POWER_MANAGER
#define AMR_CONTROLLER_LOW_POWER_MANAGER

#include "amr_state_machine.h"
#include <memory>

namespace amr_controller{

class LowPowerManager
{
private:
  std::shared_ptr<AMRStateMachine> state_machine_;
  void check_low_power();
  void send_low_power_event();

public:
  int current_battery_level_;
  void notify_battery_changed(int level);
  void notify_receive_infrared_signal();
  LowPowerManager(std::shared_ptr<AMRStateMachine> & state_machine);
  ~LowPowerManager();

};

}

#endif